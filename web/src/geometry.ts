import type { Face, Segment, Vec2, Vec3 } from './types';

const SNAP = 1e-3;

// Moves every edge of a convex polygon inward by gap; corners land where neighbouring edges meet.
export function insetPolygon(poly: readonly Vec2[], gap: number): Vec2[] {
  const n = poly.length;
  const area = poly.reduce((sum, a, i) => {
    const b = poly[(i + 1) % n]!;
    return sum + a[0] * b[1] - b[0] * a[1];
  }, 0);
  const inward = area >= 0 ? 1 : -1;
  // each edge as a unit normal pointing in and its offset along it
  const edges = poly.map((a, i) => {
    const b = poly[(i + 1) % n]!;
    const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const nx = (-(b[1] - a[1]) / len) * inward;
    const ny = ((b[0] - a[0]) / len) * inward;
    return { nx, ny, d: nx * a[0] + ny * a[1] + gap };
  });
  return poly.map((p, i) => {
    const e1 = edges[(i + n - 1) % n]!;
    const e2 = edges[i]!;
    const det = e1.nx * e2.ny - e1.ny * e2.nx;
    if (Math.abs(det) < 1e-12) return [p[0] + e2.nx * gap, p[1] + e2.ny * gap];
    return [(e1.d * e2.ny - e2.d * e1.ny) / det, (e1.nx * e2.d - e2.nx * e1.d) / det];
  });
}

// Triangle indices of a convex polygon, fanned from corner 0.
export function fanTriangles(corners: number): number[] {
  const out: number[] = [];
  for (let i = 1; i + 1 < corners; i++) out.push(0, i, i + 1);
  return out;
}

export interface WireLevels {
  top: number;     // wire axis height on the top side
  bottom: number;  // wire axis height under the tulle
}

// A face's share of one net as continuous wires: top runs, the drop through each hole, bottom
// runs. Each chain ends at a free end or at a junction of three or more.
export function wireChains(segments: readonly Segment[], face: number, levels: WireLevels): Vec3[][] {
  const points = new Map<string, Vec3>();
  const adjacent = new Map<string, number[]>();
  const edges: [string, string][] = [];
  const node = (p: Vec2, z: number): string => {
    const key = `${p[0].toFixed(6)},${p[1].toFixed(6)},${z}`;
    if (!points.has(key)) {
      points.set(key, [p[0], p[1], z]);
      adjacent.set(key, []);
    }
    return key;
  };
  const link = (u: string, v: string): void => {
    if (u === v) return;
    adjacent.get(u)!.push(edges.length);
    adjacent.get(v)!.push(edges.length);
    edges.push([u, v]);
  };
  for (const s of segments) {
    if (s.a.face !== face || s.b.face !== face) continue;
    if (s.kind === 'through') link(node(s.a.pos, levels.top), node(s.a.pos, levels.bottom));
    else if (s.kind === 'run' || s.kind === 'pad') {
      const z = s.side === 'bottom' ? levels.bottom : levels.top;
      link(node(s.a.pos, z), node(s.b.pos, z));
    }
  }

  const used = new Array<boolean>(edges.length).fill(false);
  const walk = (start: string, first: number): Vec3[] => {
    const chain: Vec3[] = [points.get(start)!];
    let at = start;
    let e = first;
    for (;;) {
      used[e] = true;
      const [u, v] = edges[e]!;
      at = u === at ? v : u;
      chain.push(points.get(at)!);
      const next = adjacent.get(at)!;
      if (next.length !== 2) return chain;
      const other = next.find((i) => !used[i]);
      if (other === undefined) return chain;
      e = other;
    }
  };
  const chains: Vec3[][] = [];
  for (const [key, list] of adjacent)
    if (list.length !== 2) for (const e of list) if (!used[e]) chains.push(walk(key, e));
  for (let e = 0; e < edges.length; e++) if (!used[e]) chains.push(walk(edges[e]![0], e));
  return chains;
}

// Polyline with each bend replaced by a quadratic arc of up to `radius`, sampled in `steps`.
export function roundCorners(path: readonly Vec3[], radius: number, steps: number): Vec3[] {
  if (path.length < 3) return [...path];
  const sub = (p: Vec3, q: Vec3): Vec3 => [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
  const len = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);
  const out: Vec3[] = [path[0]!];
  for (let i = 1; i < path.length - 1; i++) {
    const p = path[i]!;
    const back = sub(path[i - 1]!, p);
    const ahead = sub(path[i + 1]!, p);
    const lb = len(back);
    const la = len(ahead);
    const straight = (back[0] * ahead[0] + back[1] * ahead[1] + back[2] * ahead[2]) / (lb * la) < -1 + 1e-9;
    // half of each leg at most, so neighbouring arcs never overlap
    const r = Math.min(radius, lb / 2, la / 2);
    if (straight || r <= 0) {
      out.push(p);
      continue;
    }
    const p1: Vec3 = [p[0] + (back[0] / lb) * r, p[1] + (back[1] / lb) * r, p[2] + (back[2] / lb) * r];
    const p2: Vec3 = [p[0] + (ahead[0] / la) * r, p[1] + (ahead[1] / la) * r, p[2] + (ahead[2] / la) * r];
    for (let k = 0; k <= steps; k++) {
      const t = k / steps;
      const w0 = (1 - t) * (1 - t);
      const w1 = 2 * t * (1 - t);
      const w2 = t * t;
      out.push([w0 * p1[0] + w1 * p[0] + w2 * p2[0], w0 * p1[1] + w1 * p[1] + w2 * p2[1], w0 * p1[2] + w1 * p[2] + w2 * p2[2]]);
    }
  }
  out.push(path[path.length - 1]!);
  return out;
}

// Cable across a hinge: from hinge point ha on one face to hb on the other, held `level` off
// each face along its normal (negative for the underside), turning with the fold.
export function hingeArc(ha: Vec3, na: Vec3, hb: Vec3, nb: Vec3, level: number, steps: number): Vec3[] {
  const dot = Math.max(-1, Math.min(1, na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2]));
  const angle = Math.acos(dot);
  const out: Vec3[] = [];
  for (let k = 0; k <= steps; k++) {
    const t = k / steps;
    // slerp between the two normals; plain lerp when they are parallel
    const wa = angle < 1e-9 ? 1 - t : Math.sin((1 - t) * angle) / Math.sin(angle);
    const wb = angle < 1e-9 ? t : Math.sin(t * angle) / Math.sin(angle);
    const n: Vec3 = [wa * na[0] + wb * nb[0], wa * na[1] + wb * nb[1], wa * na[2] + wb * nb[2]];
    const len = Math.hypot(n[0], n[1], n[2]);
    out.push([
      ha[0] + (hb[0] - ha[0]) * t + (level * n[0]) / len,
      ha[1] + (hb[1] - ha[1]) * t + (level * n[1]) / len,
      ha[2] + (hb[2] - ha[2]) * t + (level * n[2]) / len,
    ]);
  }
  return out;
}

// kiri's fold easing: close a fixed share of the remaining gap each frame.
export function easeToward(current: number, target: number, rate: number): number {
  const next = current + (target - current) * rate;
  return Math.abs(target - next) < SNAP ? target : next;
}

// Rounded-end housing outline: two half-circles joined by straight sides, counter-clockwise.
export function stadium(centre: Vec2, dir: Vec2, length: number, width: number, arcSegments = 8): Vec2[] {
  const r = width / 2;
  const half = Math.max(0, length / 2 - r);
  const n: Vec2 = [-dir[1], dir[0]];
  const pts: Vec2[] = [];
  for (const end of [1, -1]) {
    const c: Vec2 = [centre[0] + dir[0] * half * end, centre[1] + dir[1] * half * end];
    for (let i = 0; i <= arcSegments; i++) {
      const a = -Math.PI / 2 + (Math.PI * i) / arcSegments;
      const u = Math.cos(a) * end;
      const v = Math.sin(a) * end;
      pts.push([c[0] + (dir[0] * u + n[0] * v) * r, c[1] + (dir[1] * u + n[1] * v) * r]);
    }
  }
  return pts;
}

// Distance from the housing centre to each magnet, centred in the end beyond the pin row.
export function magnetOffset(length: number, pins: number, pitch: number): number {
  const row = (pins - 1) * pitch;
  return row / 2 + (length - row) / 4;
}

// A folded point in a face's own frame: flat x, y and height above its top side.
export function toLocal(face: Face, p: Vec3): Vec3 {
  const r = face.rotation;
  const d = [0, 1, 2].map((i) => p[i]! - face.offset[i]!);
  const col = (j: 0 | 1 | 2): number => r[0][j] * d[0]! + r[1][j] * d[1]! + r[2][j] * d[2]!;
  return [col(0), col(1), col(2)];
}

// Signed height of a folded point above a face's top side.
export function heightAbove(face: Face, p: Vec3): number {
  return toLocal(face, p)[2];
}

interface Placed {
  pos: Vec2;
  axis: Vec2;  // footprint x on the face
  body: Vec2;  // size along and across the axis
}

// Footprint frame to face: x along the axis, y across it.
function fromPart(c: Placed, x: number, y: number): Vec2 {
  const [ax, ay] = c.axis;
  return [c.pos[0] + ax * x - ay * y, c.pos[1] + ay * x + ax * y];
}

interface BodyPart extends Placed {
  kind: 'led' | 'battery';
  pads: readonly { pos: Vec2; size: Vec2; round: boolean }[];
}

// The rigid body the router keeps cables off, as in the core: an LED package between its pads,
// a holder from the inner edge of its + tab to the far end of the footprint.
export function bodyOutline(c: BodyPart): Vec2[] {
  const along = (p: Vec2): number => (p[0] - c.pos[0]) * c.axis[0] + (p[1] - c.pos[1]) * c.axis[1];
  let lo: number;
  let hi: number;
  let half: number;
  if (c.kind === 'battery') {
    const tab = c.pads.find((p) => !p.round);
    lo = tab ? along(tab.pos) + tab.size[0] / 2 : -c.body[0] / 2;
    hi = c.body[0] / 2;
    half = c.body[1] / 2;
  } else {
    hi = Math.min(...c.pads.map((p) => Math.abs(along(p.pos)) - p.size[0] / 2));
    lo = -hi;
    half = Math.max(...c.pads.map((p) => p.size[1] / 2));
  }
  return [fromPart(c, lo, -half), fromPart(c, hi, -half), fromPart(c, hi, half), fromPart(c, lo, half)];
}

// Pad rectangle at its own position, turned with the part.
export function padOutline(c: Placed, pad: { pos: Vec2; size: Vec2 }): Vec2[] {
  const [w, h] = [pad.size[0] / 2, pad.size[1] / 2];
  const at = (x: number, y: number): Vec2 => {
    const p = fromPart({ ...c, pos: [0, 0] }, x, y);
    return [pad.pos[0] + p[0], pad.pos[1] + p[1]];
  };
  return [at(-w, -h), at(w, -h), at(w, h), at(-w, h)];
}

// UL1007 22 AWG, for results written before the solver exported sizes.
const FALLBACK_CABLE = 1.57;
const FALLBACK_HOLE = 1.77;

export function cableSizes(params: Record<string, unknown>): { wireRadius: number; holeRadius: number } {
  const d = (k: string, fallback: number): number => (typeof params[k] === 'number' ? (params[k] as number) : fallback);
  return { wireRadius: d('cableDiameter', FALLBACK_CABLE) / 2, holeRadius: d('holeDiameter', FALLBACK_HOLE) / 2 };
}

// Where a level cable crosses one already lying at the same level, carry it over by `lift`
// (away from the tile: up on top, down underneath), rising over `ramp` on each side.
export function bumpOver(path: readonly Vec3[], under: readonly (readonly Vec3[])[], lift: number, ramp: number): Vec3[] {
  const out: Vec3[] = [path[0]!];
  for (let i = 1; i < path.length; i++) {
    const p = path[i - 1]!;
    const q = path[i]!;
    const len = Math.hypot(q[0] - p[0], q[1] - p[1]);
    const crossings: number[] = [];
    if (len > 0 && Math.abs(p[2] - q[2]) < 1e-9) {
      for (const u of under) {
        for (let j = 1; j < u.length; j++) {
          const t = crossAt(p, q, u[j - 1]!, u[j]!);
          if (t !== null) crossings.push(t);
        }
      }
    }
    const up = p[2] >= 0 ? lift : -lift;
    const at = (t: number, dz: number): Vec3 => [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, p[2] + dz];
    for (const t of crossings.sort((a, b) => a - b)) {
      const r = ramp / len;
      out.push(at(Math.max(0, t - r), 0), at(t, up), at(Math.min(1, t + r), 0));
    }
    out.push(q);
  }
  return out;
}

// Parameter along p-q where it crosses u-v at the same level, or null.
function crossAt(p: Vec3, q: Vec3, u: Vec3, v: Vec3): number | null {
  if (Math.abs(u[2] - p[2]) > 1e-6 || Math.abs(v[2] - p[2]) > 1e-6) return null;
  const rx = q[0] - p[0];
  const ry = q[1] - p[1];
  const sx = v[0] - u[0];
  const sy = v[1] - u[1];
  const denom = rx * sy - ry * sx;
  if (Math.abs(denom) < 1e-12) return null;
  const t = ((u[0] - p[0]) * sy - (u[1] - p[1]) * sx) / denom;
  const s = ((u[0] - p[0]) * ry - (u[1] - p[1]) * rx) / denom;
  return t > 0 && t < 1 && s >= 0 && s <= 1 ? t : null;
}
