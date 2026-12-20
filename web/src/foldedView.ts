import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { NET_COLOR, IDLE_COLOR } from './colors';
import { foldPoint } from './fold';
import type { Anchor, Face, NetName, RouteResult, Vec2, Vec3 } from './types';

const WIRE_LIFT = 0.25;
const FACE_COLORS = [0x88aacc, 0xccaa88, 0xaaccaa, 0xccaacc];

function threeColor(net: NetName | null): THREE.Color {
  return new THREE.Color(net === null ? IDLE_COLOR : NET_COLOR[net]);
}

function v3(p: Vec3): THREE.Vector3 {
  return new THREE.Vector3(p[0], p[1], p[2]);
}

export class FoldedView {
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(40, 1, 0.1, 2000);
  private readonly renderer = new THREE.WebGLRenderer({ antialias: true });
  private readonly controls: OrbitControls;
  private readonly content = new THREE.Group();
  private result: RouteResult | null = null;
  private t = 1;
  private framed = false;

  constructor(private readonly host: HTMLElement) {
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.renderer.setClearColor(0xffffff);
    host.appendChild(this.renderer.domElement);
    this.scene.add(this.content);
    this.scene.add(new THREE.AmbientLight(0xffffff, 1));
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(60, -120, 110);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.addEventListener('change', () => this.draw());
    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
  }

  setResult(r: RouteResult): void {
    this.result = r;
    this.rebuild();
    if (!this.framed) this.frame(r);
  }

  setFold(t: number): void {
    this.t = t;
    this.rebuild();
  }

  private frame(r: RouteResult): void {
    const c = r.faces[0]!.flat.reduce<Vec2>((a, p) => [a[0] + p[0] / 3, a[1] + p[1] / 3], [0, 0]);
    this.controls.target.set(c[0], c[1], -15);
    this.controls.update();
    this.framed = true;
  }

  private resize(): void {
    const w = Math.max(1, this.host.clientWidth);
    const h = Math.max(1, this.host.clientHeight);
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.draw();
  }

  private draw(): void {
    this.renderer.render(this.scene, this.camera);
  }

  private clear(): void {
    for (const child of [...this.content.children]) {
      this.content.remove(child);
      child.traverse((o) => {
        const m = o as THREE.Mesh;
        m.geometry?.dispose();
        const mat = m.material as THREE.Material | undefined;
        mat?.dispose();
      });
    }
  }

  private rebuild(): void {
    const r = this.result;
    if (r === null) return;
    this.clear();
    const faceOf = (id: number): Face => r.faces[id]!;
    const at = (a: Anchor, z = 0): THREE.Vector3 => v3(foldPoint(faceOf(a.face), a.pos, this.t, z));
    const onFace = (face: number, p: Vec2, z = 0): THREE.Vector3 => v3(foldPoint(faceOf(face), p, this.t, z));

    for (const f of r.faces) {
      const pts = f.flat.map((p) => onFace(f.id, p));
      const geo = new THREE.BufferGeometry().setFromPoints(pts);
      geo.setIndex([0, 1, 2]);
      const mat = new THREE.MeshBasicMaterial({
        color: FACE_COLORS[f.id % FACE_COLORS.length], transparent: true, opacity: 0.35, side: THREE.DoubleSide,
      });
      this.content.add(new THREE.Mesh(geo, mat));
      const outline = new THREE.LineLoop(
        new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineBasicMaterial({ color: 0x333333 }),
      );
      this.content.add(outline);
    }

    for (const net of r.nets) {
      const pts: THREE.Vector3[] = [];
      for (const s of net.segments) {
        if (s.kind === 'flip' || s.kind === 'pogo') continue;
        const z = s.side === 'bottom' ? -WIRE_LIFT : WIRE_LIFT;
        pts.push(at(s.a, z), at(s.b, z));
      }
      const geo = new THREE.BufferGeometry().setFromPoints(pts);
      this.content.add(new THREE.LineSegments(geo, new THREE.LineBasicMaterial({ color: threeColor(net.name) })));
    }

    const dots: { p: THREE.Vector3; color: THREE.Color; size: number }[] = [];
    for (const h of r.holes) dots.push({ p: onFace(h.face, h.pos), color: threeColor(h.net), size: h.net ? 2.2 : 1.2 });
    for (const c of r.components) {
      for (const pad of c.pads) dots.push({ p: onFace(c.face, pad.pos, WIRE_LIFT), color: threeColor(pad.net), size: 3 });
      dots.push({ p: onFace(c.face, c.pos, WIRE_LIFT), color: new THREE.Color(c.kind === 'battery' ? 0x444444 : 0xe0b800), size: 5 });
    }
    for (const p of r.pogoPairs) {
      dots.push({ p: at(p.pin), color: threeColor(p.net), size: 4 });
      dots.push({ p: at(p.pad), color: threeColor(p.net), size: 4 });
      const link = new THREE.BufferGeometry().setFromPoints([at(p.pin), at(p.pad)]);
      this.content.add(new THREE.Line(link, new THREE.LineDashedMaterial({ color: threeColor(p.net), dashSize: 1, gapSize: 1 })));
    }
    this.content.add(this.points(dots));
    this.content.children.forEach((o) => {
      if (o instanceof THREE.Line) o.computeLineDistances();
    });
    this.draw();
  }

  private points(dots: { p: THREE.Vector3; color: THREE.Color; size: number }[]): THREE.Group {
    const group = new THREE.Group();
    for (const d of dots) {
      const m = new THREE.Mesh(new THREE.SphereGeometry(d.size * 0.25, 8, 6), new THREE.MeshBasicMaterial({ color: d.color }));
      m.position.copy(d.p);
      group.add(m);
    }
    return group;
  }
}
