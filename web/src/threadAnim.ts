import * as THREE from 'three';
import { mapFlatToFolded } from './fold';
import type { Face, ThreadCable, Vec3 } from './types';

export interface Levels {
  top: number;     // height of a cable on top, above the face plane
  bottom: number;  // height of a cable underneath
}

// A cable's centreline in the folded pose: along its side on each face, straight down or up
// through each hole, and across each pogo joint.
export function cablePoints(c: ThreadCable, faces: readonly Face[], levels: Levels): Vec3[] {
  const pts: Vec3[] = [];
  let level = levels.top;
  const at = (face: number, pos: readonly [number, number], z: number): Vec3 => mapFlatToFolded(faces[face]!, [pos[0], pos[1]], z);
  const push = (p: Vec3): void => {
    const last = pts[pts.length - 1];
    if (last === undefined || Math.hypot(p[0] - last[0], p[1] - last[1], p[2] - last[2]) > 1e-9) pts.push(p);
  };
  c.steps.forEach((s, i) => {
    if (i === 0) {
      level = s.side === 'bottom' ? levels.bottom : levels.top;
      push(at(s.at.face, s.at.pos, level));
      return;
    }
    if (s.action === 'lay') {
      const want = s.side === 'bottom' ? levels.bottom : levels.top;
      if (want !== level) {
        const prev = c.steps[i - 1]!;
        push(at(prev.at.face, prev.at.pos, want));
        level = want;
      }
      push(at(s.at.face, s.at.pos, level));
    } else if (s.action === 'pass') {
      level = level === levels.top ? levels.bottom : levels.top;
      push(at(s.at.face, s.at.pos, level));
    } else if (s.action === 'pogo') {
      push(at(s.at.face, s.at.pos, level));
    }
  });
  return pts;
}

// Length along the cable at which each step is reached.
export function stepMarks(c: ThreadCable, faces: readonly Face[], levels: Levels): number[] {
  return c.steps.map((_, i) => pathLength(cablePoints({ ...c, steps: c.steps.slice(0, i + 1) }, faces, levels)));
}

export function pathLength(path: readonly Vec3[]): number {
  let len = 0;
  for (let i = 1; i < path.length; i++) len += Math.hypot(...([0, 1, 2].map((k) => path[i]![k]! - path[i - 1]![k]!) as [number, number, number]));
  return len;
}

// The polyline up to `length` along it.
export function cutPath(path: readonly Vec3[], length: number): Vec3[] {
  if (path.length === 0) return [];
  const out: Vec3[] = [path[0]!];
  let left = length;
  for (let i = 1; i < path.length; i++) {
    const a = path[i - 1]!;
    const b = path[i]!;
    const seg = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    if (left >= seg) {
      out.push(b);
      left -= seg;
      continue;
    }
    if (left > 0) {
      const t = left / seg;
      out.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])]);
    }
    break;
  }
  return out;
}

// Which cable a running length over all cables falls in, and how far along it.
export function locate(lengths: readonly number[], run: number): { cable: number; along: number } {
  if (lengths.length === 0) return { cable: -1, along: 0 };
  let left = Math.max(0, run);
  for (let i = 0; i < lengths.length; i++) {
    if (left < lengths[i]! || i === lengths.length - 1) return { cable: i, along: Math.min(left, lengths[i]!) };
    left -= lengths[i]!;
  }
  return { cable: lengths.length - 1, along: lengths[lengths.length - 1]! };
}

function tubeMesh(path: readonly Vec3[], radius: number, mat: THREE.Material): THREE.Object3D {
  const g = new THREE.Group();
  const pts = path.map((p) => new THREE.Vector3(p[0], p[1], p[2]));
  if (pts.length >= 2) {
    const curve = new THREE.CurvePath<THREE.Vector3>();
    for (let i = 1; i < pts.length; i++) curve.add(new THREE.LineCurve3(pts[i - 1]!, pts[i]!));
    g.add(new THREE.Mesh(new THREE.TubeGeometry(curve, Math.max(4, pts.length * 3), radius, 8, false), mat));
  }
  return g;
}

// Grows a net's cables one after another in threading order, with a needle at the cable's end.
export class ThreadAnimator {
  readonly group = new THREE.Group();
  private paths: Vec3[][] = [];
  private marks: number[][] = [];
  private lengths: number[] = [];
  private shown = -1;  // cables drawn in full
  private readonly done = new THREE.Group();
  private head = new THREE.Group();
  private readonly needle: THREE.Mesh;

  constructor(private readonly radius: number, private readonly mat: THREE.Material) {
    this.needle = new THREE.Mesh(new THREE.SphereGeometry(radius * 1.8, 16, 12), new THREE.MeshStandardMaterial({ color: '#1f6feb', roughness: 0.4 }));
    this.group.add(this.done, this.head, this.needle);
  }

  setCables(cables: readonly ThreadCable[], faces: readonly Face[], levels: Levels): void {
    this.paths = cables.map((c) => cablePoints(c, faces, levels));
    this.marks = cables.map((c) => stepMarks(c, faces, levels));
    this.lengths = this.paths.map(pathLength);
    this.shown = -1;
    this.clear(this.done);
    this.clear(this.head);
  }

  get total(): number {
    return this.lengths.reduce((a, b) => a + b, 0);
  }

  startOf(cable: number): number {
    return this.lengths.slice(0, cable).reduce((a, b) => a + b, 0);
  }

  // Shows everything threaded up to `run` mm; returns the cable and step being threaded.
  show(run: number): { cable: number; step: number } {
    const where = locate(this.lengths, run);
    if (where.cable < 0) return { cable: -1, step: -1 };
    if (this.shown !== where.cable) {
      this.clear(this.done);
      for (let i = 0; i < where.cable; i++) this.done.add(tubeMesh(this.paths[i]!, this.radius, this.mat));
      this.shown = where.cable;
    }
    this.clear(this.head);
    const part = cutPath(this.paths[where.cable]!, where.along);
    this.head.add(tubeMesh(part, this.radius, this.mat));
    const tip = part[part.length - 1]!;
    this.needle.position.set(tip[0], tip[1], tip[2]);
    const marks = this.marks[where.cable]!;
    let step = 0;
    while (step + 1 < marks.length && marks[step + 1]! <= where.along + 1e-9) step++;
    return { cable: where.cable, step };
  }

  private clear(g: THREE.Group): void {
    for (const o of [...g.children]) {
      g.remove(o);
      o.traverse((m) => (m as THREE.Mesh).geometry?.dispose());
    }
  }
}
