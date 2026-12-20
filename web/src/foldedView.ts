import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { BACKGROUND, BATTERY, CLOTH, COPPER, HINGE, MASK, NET_COLOR, TILE } from './colors';
import { facePose } from './fold';
import { easeToward, insetTriangle, pinDepth, ribbon } from './geometry';
import type { Face, RouteResult, Vec2 } from './types';

const TILE_THICK = 1.5;
const TILE_GAP = 0.8;
const WIRE_WIDTH = 0.6;
const LIFT = 0.04;  // keeps coplanar layers from z-fighting
const HOLE_RADIUS = 0.5;
const LED_SIZE: readonly [number, number, number] = [3.2, 1.8, 0.9];
const BATTERY_RADIUS = 6;
const BATTERY_HEIGHT = 2.2;
const POGO_RADIUS = 0.35;
const FOLD_EASE = 0.05;

function standard(color: string, roughness: number): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({ color, roughness, metalness: 0, flatShading: true, side: THREE.DoubleSide });
}

// Flat-coordinate geometry for one face; its group's matrix carries the fold.
function triangleMesh(tri: readonly Vec2[], z: number, material: THREE.Material): THREE.Mesh {
  const geo = new THREE.BufferGeometry().setFromPoints(tri.map((p) => new THREE.Vector3(p[0], p[1], z)));
  geo.setIndex([0, 1, 2]);
  geo.computeVertexNormals();
  return new THREE.Mesh(geo, material);
}

function prism(tri: readonly Vec2[], z0: number, z1: number, material: THREE.Material): THREE.Mesh {
  const shape = new THREE.Shape(tri.map((p) => new THREE.Vector2(p[0], p[1])));
  const geo = new THREE.ExtrudeGeometry(shape, { depth: z1 - z0, bevelEnabled: false });
  geo.translate(0, 0, z0);
  return new THREE.Mesh(geo, material);
}

function quad(pts: readonly Vec2[], z: number, material: THREE.Material): THREE.Mesh {
  const geo = new THREE.BufferGeometry().setFromPoints(pts.map((p) => new THREE.Vector3(p[0], p[1], z)));
  geo.setIndex([0, 1, 2, 0, 2, 3]);
  geo.computeVertexNormals();
  return new THREE.Mesh(geo, material);
}

function poseMatrix(face: Face, t: number): THREE.Matrix4 {
  const { rotation: r, offset: o } = facePose(face, t);
  return new THREE.Matrix4().set(
    r[0][0], r[0][1], r[0][2], o[0],
    r[1][0], r[1][1], r[1][2], o[1],
    r[2][0], r[2][1], r[2][2], o[2],
    0, 0, 0, 1,
  );
}

export class FoldedView {
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(50, 1, 0.5, 2000);
  private readonly renderer = new THREE.WebGLRenderer({ antialias: true });
  private readonly controls: OrbitControls;
  private readonly content = new THREE.Group();
  private faceGroups: THREE.Group[] = [];
  private result: RouteResult | null = null;
  private fold = 0;
  private target = 1;
  private framed = false;
  private readonly materials = {
    tile: standard(TILE, 0.6),
    cloth: (() => {
      const m = standard(CLOTH, 0.95);
      m.polygonOffset = true;
      m.polygonOffsetFactor = 4;
      m.polygonOffsetUnits = 4;
      return m;
    })(),
    hinge: new THREE.LineBasicMaterial({ color: HINGE }),
    pwr: new THREE.MeshBasicMaterial({ color: NET_COLOR.PWR, side: THREE.DoubleSide }),
    gnd: new THREE.MeshBasicMaterial({ color: NET_COLOR.GND, side: THREE.DoubleSide }),
    hole: new THREE.MeshBasicMaterial({ color: '#30343a', side: THREE.DoubleSide }),
    copper: standard(COPPER, 0.5),
    mask: new THREE.MeshBasicMaterial({ color: MASK, side: THREE.DoubleSide }),
    battery: standard(BATTERY, 0.35),
  };

  constructor(private readonly host: HTMLElement, private readonly onFold: (t: number) => void) {
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.renderer.setClearColor(BACKGROUND);
    this.scene.background = new THREE.Color(BACKGROUND);
    host.appendChild(this.renderer.domElement);
    this.scene.add(this.content);
    // flaps fold below the centre face; turn the model over so it stands on that face
    this.content.rotation.x = Math.PI;

    this.scene.add(new THREE.AmbientLight(0xffffff, 0.65));
    const key = new THREE.DirectionalLight(0xffffff, 0.9);
    key.position.set(1, -1, 2);
    const fill = new THREE.DirectionalLight(0xffffff, 0.35);
    fill.position.set(-1, 1, 0.5);
    this.scene.add(key, fill);

    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.screenSpacePanning = true;

    if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) this.fold = 1;
    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
    this.renderer.setAnimationLoop(() => this.tick());
  }

  setResult(r: RouteResult): void {
    this.result = r;
    this.rebuild();
    if (!this.framed) this.frame(r);
  }

  setTarget(t: number): void {
    this.target = t;
  }

  // Back to flat, then fold again.
  replay(): void {
    this.fold = 0;
    this.target = 1;
    this.applyFold();
  }

  private tick(): void {
    if (this.fold !== this.target) {
      this.fold = easeToward(this.fold, this.target, FOLD_EASE);
      this.applyFold();
      this.onFold(this.fold);
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  private frame(r: RouteResult): void {
    const pts = r.faces.flatMap((f) => f.folded);
    const box = new THREE.Box3().setFromPoints(pts.map((p) => new THREE.Vector3(p[0], -p[1], -p[2])));
    const centre = box.getCenter(new THREE.Vector3());
    const reach = 1.25 * box.getSize(new THREE.Vector3()).length();
    this.controls.target.copy(centre);
    this.camera.position.set(centre.x + reach * 0.75, centre.y - reach, centre.z + reach * 0.6);
    this.controls.update();
    this.framed = true;
  }

  private resize(): void {
    const w = Math.max(1, this.host.clientWidth);
    const h = Math.max(1, this.host.clientHeight);
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  private applyFold(): void {
    const r = this.result;
    if (r === null) return;
    this.faceGroups.forEach((g, i) => {
      g.matrix.copy(poseMatrix(r.faces[i]!, this.fold));
      g.matrixWorldNeedsUpdate = true;
    });
  }

  private rebuild(): void {
    const r = this.result;
    if (r === null) return;
    for (const g of this.faceGroups) {
      this.content.remove(g);
      g.traverse((o) => (o as THREE.Mesh).geometry?.dispose());
    }
    this.faceGroups = r.faces.map((f) => {
      const g = new THREE.Group();
      g.matrixAutoUpdate = false;
      this.content.add(g);
      this.addTile(g, f);
      return g;
    });
    this.addWires(r);
    this.addHoles(r);
    this.addParts(r);
    this.addPogos(r);
    this.applyFold();
  }

  private addTile(g: THREE.Group, f: Face): void {
    const tri = f.flat;
    g.add(triangleMesh(tri, 0, this.materials.cloth));
    g.add(prism(insetTriangle([tri[0]!, tri[1]!, tri[2]!], TILE_GAP), 0, TILE_THICK, this.materials.tile));
    f.sides.forEach((side, k) => {
      if (side.kind !== 'hinge') return;
      const a = tri[k]!;
      const b = tri[(k + 1) % 3]!;
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(a[0], a[1], LIFT), new THREE.Vector3(b[0], b[1], LIFT)]);
      g.add(new THREE.Line(geo, this.materials.hinge));
    });
  }

  private addWires(r: RouteResult): void {
    for (const net of r.nets) {
      const mat = net.name === 'PWR' ? this.materials.pwr : this.materials.gnd;
      for (const s of net.segments) {
        if (s.kind !== 'run' && s.kind !== 'pad') continue;
        const strip = ribbon(s.a.pos, s.b.pos, WIRE_WIDTH);
        if (strip === null) continue;
        // top runs lie on the tile, bottom runs under the tulle
        const z = s.side === 'bottom' ? -LIFT : TILE_THICK + LIFT;
        this.faceGroups[s.a.face]!.add(quad(strip, z, mat));
      }
    }
  }

  private addHoles(r: RouteResult): void {
    const geo = new THREE.CircleGeometry(HOLE_RADIUS, 16);
    for (const h of r.holes) {
      if (h.net === null) continue;
      const m = new THREE.Mesh(geo, this.materials.hole);
      m.position.set(h.pos[0], h.pos[1], TILE_THICK + LIFT / 2);
      this.faceGroups[h.face]!.add(m);
    }
  }

  private addParts(r: RouteResult): void {
    for (const c of r.components) {
      const g = this.faceGroups[c.face]!;
      if (c.kind === 'battery') {
        const geo = new THREE.CylinderGeometry(BATTERY_RADIUS, BATTERY_RADIUS, BATTERY_HEIGHT, 48);
        geo.rotateX(Math.PI / 2);
        const m = new THREE.Mesh(geo, this.materials.battery);
        m.position.set(c.pos[0], c.pos[1], TILE_THICK + BATTERY_HEIGHT / 2 + 2 * LIFT);
        g.add(m);
        continue;
      }
      const [p, q] = c.pads;
      const angle = p && q ? Math.atan2(p.pos[1] - q.pos[1], p.pos[0] - q.pos[0]) : 0;
      const body = new THREE.Mesh(new THREE.BoxGeometry(...LED_SIZE), this.materials.copper);
      body.position.set(c.pos[0], c.pos[1], TILE_THICK + LED_SIZE[2] / 2 + 2 * LIFT);
      body.rotation.z = angle;
      g.add(body);
      for (const pad of c.pads) {
        const m = new THREE.Mesh(new THREE.PlaneGeometry(1.2, 1.2), this.materials.mask);
        m.position.set(pad.pos[0], pad.pos[1], TILE_THICK + 2 * LIFT);
        m.rotation.z = angle;
        g.add(m);
      }
    }
  }

  private addPogos(r: RouteResult): void {
    for (const p of r.pogoPairs) {
      if (p.net === null) continue;
      const mat = p.net === 'PWR' ? this.materials.pwr : this.materials.gnd;
      const pinFace = r.faces[p.pin.face]!;
      const depth = pinDepth(pinFace, p);
      // the pin is rigid with its tile, so it rides in that tile's group; it runs from the tile top to its tip
      const top = depth < 0 ? TILE_THICK : 0;
      const post = new THREE.Mesh(new THREE.CylinderGeometry(POGO_RADIUS, POGO_RADIUS, Math.abs(top - depth), 12), mat);
      post.rotation.x = Math.PI / 2;
      post.position.set(p.pin.pos[0], p.pin.pos[1], (top + depth) / 2);
      this.faceGroups[p.pin.face]!.add(post);
      // an inward pin meets the other tile from below, on the tulle side
      const pad = new THREE.Mesh(new THREE.CircleGeometry(POGO_RADIUS * 2.2, 16), this.materials.mask);
      pad.position.set(p.pad.pos[0], p.pad.pos[1], depth < 0 ? -LIFT : TILE_THICK + LIFT);
      this.faceGroups[p.pad.face]!.add(pad);
    }
  }
}
