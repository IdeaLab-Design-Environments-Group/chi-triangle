import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { ConvexGeometry } from 'three/examples/jsm/geometries/ConvexGeometry.js';
import { BACKGROUND, BATTERY, CLOTH, COPPER, GOLD, HINGE, HOUSING, HOUSING_FEMALE, MAGNET, NET_COLOR, TILE } from './colors';
import { facePoses } from './fold';
import type { Pose } from './fold';
import { bodyOutline, bumpOver, cableSizes, easeToward, fanTriangles, hingeArc, insetPolygon, magnetOffset, padOutline, roundCorners, stadium, wireChains } from './geometry';
import { modelGroup, partMatrix, partModel } from './partModels';
import type { Face, Housing, PogoConnector, RouteResult, Segment, Vec2, Vec3 } from './types';

const TILE_THICK = 1.5;
const TILE_GAP = 0.8;
const WIRE_BEND = 0.8;    // bend radius where a wire turns or drops through a hole
const LIFT = 0.04;  // keeps coplanar layers from z-fighting
const LED_HEIGHT = 0.9;      // not in the footprint
const HOLDER_HEIGHT = 1.0;   // not in the footprint
const CR2032_RADIUS = 10;    // 20 x 3.2 mm coin cell
const CR2032_HEIGHT = 3.2;
const POGO_RADIUS = 0.35;
const MALE_HEIGHT = 2.0;
const FEMALE_HEIGHT = 1.2;
const MAGNET_PROUD = 0.15;
const TAIL_PROUD = 1.0;
const FOLD_EASE = 0.05;
const FOLDED = 0.995;  // fold fraction at which cuts across the inside are drawn
const TILE_OPACITY = 0.3;
const CLOTH_OPACITY = 0.2;

function seeThrough(m: THREE.MeshStandardMaterial, opacity: number): THREE.MeshStandardMaterial {
  m.transparent = true;
  m.opacity = opacity;
  m.depthWrite = false;
  return m;
}

function standard(color: string, roughness: number): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({ color, roughness, metalness: 0, flatShading: true, side: THREE.DoubleSide });
}

// A pogo solder tail from z0 up through the tile, standing proud of its top for the cable to be soldered to.
function tail(pos: Vec2, z0: number, mat: THREE.Material): THREE.Mesh {
  const top = TILE_THICK + TAIL_PROUD;
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(POGO_RADIUS, POGO_RADIUS, top - z0, 12), mat);
  mesh.rotation.x = Math.PI / 2;
  mesh.position.set(pos[0], pos[1], (top + z0) / 2);
  return mesh;
}

// Flat-coordinate geometry for one face; its group's matrix carries the fold.
function polygonMesh(poly: readonly Vec2[], z: number, material: THREE.Material): THREE.Mesh {
  const geo = new THREE.BufferGeometry().setFromPoints(poly.map((p) => new THREE.Vector3(p[0], p[1], z)));
  geo.setIndex(fanTriangles(poly.length));
  geo.computeVertexNormals();
  return new THREE.Mesh(geo, material);
}

function prism(poly: readonly Vec2[], z0: number, z1: number, material: THREE.Material): THREE.Mesh {
  const shape = new THREE.Shape(poly.map((p) => new THREE.Vector2(p[0], p[1])));
  const geo = new THREE.ExtrudeGeometry(shape, { depth: z1 - z0, bevelEnabled: false });
  geo.translate(0, 0, z0);
  return new THREE.Mesh(geo, material);
}

// One wire as a round tube with rounded bends and a ball on each end to close it.
function tube(path: readonly Vec3[], mat: THREE.Material, radius: number): THREE.Group {
  const g = new THREE.Group();
  const pts = roundCorners(path, WIRE_BEND, 6).map((p) => new THREE.Vector3(p[0], p[1], p[2]));
  const curve = new THREE.CurvePath<THREE.Vector3>();
  for (let i = 1; i < pts.length; i++) curve.add(new THREE.LineCurve3(pts[i - 1]!, pts[i]!));
  g.add(new THREE.Mesh(new THREE.TubeGeometry(curve, Math.max(8, pts.length * 2), radius, 10, false), mat));
  for (const end of [pts[0]!, pts[pts.length - 1]!]) {
    const ball = new THREE.Mesh(new THREE.SphereGeometry(radius, 10, 8), mat);
    ball.position.copy(end);
    g.add(ball);
  }
  return g;
}

function poseMatrix({ rotation: r, offset: o }: Pose): THREE.Matrix4 {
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
  private readonly hingeCables = new THREE.Group();  // rebuilt every fold step
  private result: RouteResult | null = null;
  private wireObjects: THREE.Object3D[] = [];
  private wiresVisible = true;
  private fold = 0;
  private target = 1;
  private framed = false;
  private wireRadius = cableSizes({}).wireRadius;
  private holeRadius = cableSizes({}).holeRadius;
  private readonly materials = {
    // see-through so stitches on the far side and under the tulle stay visible
    tile: seeThrough(standard(TILE, 0.6), TILE_OPACITY),
    cloth: (() => {
      const m = seeThrough(standard(CLOTH, 0.95), CLOTH_OPACITY);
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
    mask: new THREE.MeshBasicMaterial({ color: '#ffa50a', side: THREE.DoubleSide }),
    housing: standard(HOUSING, 0.7),
    housingFemale: standard(HOUSING_FEMALE, 0.7),
    gold: new THREE.MeshStandardMaterial({ color: GOLD, roughness: 0.3, metalness: 0.8 }),
    magnet: new THREE.MeshStandardMaterial({ color: MAGNET, roughness: 0.25, metalness: 0.9 }),
    battery: standard(BATTERY, 0.35),
    riser: seeThrough(standard(TILE, 0.6), 0.55),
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
    ({ wireRadius: this.wireRadius, holeRadius: this.holeRadius } = cableSizes(r.params));
    this.rebuild();
    if (!this.framed) this.frame(r);
  }

  // Fold at once, without easing.
  setFoldNow(t: number): void {
    this.fold = t;
    this.target = t;
    this.applyFold();
  }

  setWiresVisible(v: boolean): void {
    this.wiresVisible = v;
    for (const o of this.wireObjects) o.visible = v;
    this.hingeCables.visible = v;
  }

  // Extra objects in folded-pose coordinates, shown with the model.
  addOverlay(o: THREE.Object3D): void {
    this.content.add(o);
  }

  // Height of a cable's centre above the face plane, on top and underneath.
  cableLevels(): { top: number; bottom: number } {
    return { top: TILE_THICK + this.wireRadius, bottom: -this.wireRadius };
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
    const poses = facePoses(r.faces, this.fold);
    this.faceGroups.forEach((g, i) => {
      g.matrix.copy(poseMatrix(poses[i]!));
      g.matrixWorldNeedsUpdate = true;
    });
    this.addHingeCables(r, poses);
  }

  // Cables crossing a hinge belong to neither face, so they are bent to the current fold.
  // Cuts across the inside are joined once folded, so they appear only at full fold.
  private addHingeCables(r: RouteResult, poses: readonly Pose[]): void {
    for (const o of [...this.hingeCables.children]) {
      this.hingeCables.remove(o);
      o.traverse((m) => (m as THREE.Mesh).geometry?.dispose());
    }
    const levels = { top: TILE_THICK + this.wireRadius, bottom: -this.wireRadius };
    const place = (a: Segment['a']): [Vec3, Vec3] => {
      const m = poseMatrix(poses[a.face]!);
      const p = new THREE.Vector3(a.pos[0], a.pos[1], 0).applyMatrix4(m);
      const n = new THREE.Vector3(0, 0, 1).transformDirection(m);
      return [[p.x, p.y, p.z], [n.x, n.y, n.z]];
    };
    for (const net of r.nets) {
      const mat = net.name === 'PWR' ? this.materials.pwr : this.materials.gnd;
      for (const s of net.segments) {
        if (s.kind === 'inside') {
          if (this.fold < FOLDED) continue;
          const under = (a: Segment['a']): Vec3 => {
            const [p, n] = place(a);
            return [p[0] - n[0] * this.wireRadius, p[1] - n[1] * this.wireRadius, p[2] - n[2] * this.wireRadius];
          };
          this.hingeCables.add(tube([under(s.a), under(s.b)], mat, this.wireRadius));
          continue;
        }
        if (s.kind !== 'hinge') continue;
        const [ha, na] = place(s.a);
        const [hb, nb] = place(s.b);
        const level = s.side === 'bottom' ? levels.bottom : levels.top;
        this.hingeCables.add(tube(hingeArc(ha, na, hb, nb, level, 8), mat, this.wireRadius));
      }
    }
  }

  private rebuild(): void {
    const r = this.result;
    if (r === null) return;
    for (const g of this.faceGroups) {
      this.content.remove(g);
      g.traverse((o) => (o as THREE.Mesh).geometry?.dispose());
    }
    if (this.hingeCables.parent === null) this.content.add(this.hingeCables);
    this.faceGroups = r.faces.map((f) => {
      const g = new THREE.Group();
      g.matrixAutoUpdate = false;
      this.content.add(g);
      this.addTile(g, f);
      return g;
    });
    this.wireObjects = [];
    this.addWires(r);
    this.addHoles(r);
    this.addParts(r);
    this.addPogos(r);
    this.applyFold();
  }

  private addTile(g: THREE.Group, f: Face): void {
    const poly = f.flat;
    g.add(polygonMesh(poly, 0, this.materials.cloth));
    g.add(prism(insetPolygon(poly, TILE_GAP), 0, TILE_THICK, this.materials.tile));
    f.sides.forEach((side, k) => {
      if (side.kind !== 'hinge') return;
      const a = poly[k]!;
      const b = poly[(k + 1) % poly.length]!;
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(a[0], a[1], LIFT), new THREE.Vector3(b[0], b[1], LIFT)]);
      g.add(new THREE.Line(geo, this.materials.hinge));
    });
  }

  private addWires(r: RouteResult): void {
    const levels = { top: TILE_THICK + this.wireRadius, bottom: -this.wireRadius };
    // later nets are laid over the cables already on each face
    const laid: Vec3[][][] = r.faces.map(() => []);
    for (const net of r.nets) {
      const mat = net.name === 'PWR' ? this.materials.pwr : this.materials.gnd;
      r.faces.forEach((_, face) => {
        const chains = wireChains(net.segments, face, levels).map((c) => bumpOver(c, laid[face]!, 2 * this.wireRadius, 3 * this.wireRadius));
        for (const chain of chains) {
          const t = tube(chain, mat, this.wireRadius);
          t.visible = this.wiresVisible;
          this.wireObjects.push(t);
          this.faceGroups[face]!.add(t);
        }
        laid[face]!.push(...chains);
      });
    }
  }

  private addHoles(r: RouteResult): void {
    const geo = new THREE.CircleGeometry(this.holeRadius, 16);
    for (const h of r.holes) {
      if (!h.through) continue;
      const m = new THREE.Mesh(geo, this.materials.hole);
      m.position.set(h.pos[0], h.pos[1], TILE_THICK + LIFT / 2);
      this.faceGroups[h.face]!.add(m);
    }
  }

  // Parts as their fab library 3D models, else blocks at their footprint sizes; the cell sits under its retainer.
  private addParts(r: RouteResult): void {
    const top = TILE_THICK + 2 * LIFT;
    for (const c of r.components) {
      const g = this.faceGroups[c.face]!;
      const battery = c.kind === 'battery';
      const model = partModel(c.footprint);
      const base = model ? 0 : battery ? HOLDER_HEIGHT : LED_HEIGHT;
      if (model) {
        const placed = modelGroup(model);
        placed.applyMatrix4(partMatrix(c.pos, c.axis, top));
        g.add(placed);
      } else {
        g.add(prism(bodyOutline(c), top, top + base, battery ? this.materials.housingFemale : this.materials.copper));
      }
      if (battery) {
        const geo = new THREE.CylinderGeometry(CR2032_RADIUS, CR2032_RADIUS, CR2032_HEIGHT, 48);
        geo.rotateX(Math.PI / 2);
        const cell = new THREE.Mesh(geo, this.materials.battery);
        cell.position.set(c.pos[0], c.pos[1], top + base + LIFT + CR2032_HEIGHT / 2);
        g.add(cell);
      }
      for (const pad of c.pads) {
        if (!pad.round) {
          g.add(prism(padOutline(c, pad), top - LIFT, top, this.materials.mask));
          continue;
        }
        const disc = new THREE.Mesh(new THREE.CircleGeometry(pad.size[0] / 2, 48), this.materials.mask);
        disc.position.set(pad.pos[0], pad.pos[1], top);
        g.add(disc);
      }
    }
  }

  // Housing on the given side of its tile: +1 on top of the tile, -1 under the tulle.
  // Housing between heights back and face in a face's frame, magnets flush on its face.
  private housing(c: PogoConnector, h: Housing, back: number, face: number, mat: THREE.Material, pitch: number): THREE.Group {
    const group = new THREE.Group();
    const shape = new THREE.Shape(stadium(h.pos, h.dir, c.length, c.width).map((p) => new THREE.Vector2(p[0], p[1])));
    const geo = new THREE.ExtrudeGeometry(shape, { depth: Math.abs(face - back), bevelEnabled: false });
    geo.translate(0, 0, Math.min(back, face));
    group.add(new THREE.Mesh(geo, mat));
    const out = Math.sign(face - back);
    const m = magnetOffset(c.length, c.pins, pitch);
    for (const end of [-1, 1]) {
      const disc = new THREE.CylinderGeometry(c.magnetDiameter / 2, c.magnetDiameter / 2, MAGNET_PROUD, 24);
      disc.rotateX(Math.PI / 2);
      const mesh = new THREE.Mesh(disc, this.materials.magnet);
      mesh.position.set(h.pos[0] + h.dir[0] * m * end, h.pos[1] + h.dir[1] * m * end, face + (out * MAGNET_PROUD) / 2);
      group.add(mesh);
    }
    return group;
  }

  // Female housing under the closing tile; male housing on a riser on the other tile, parallel
  // to the female one, its pins pressing straight down. Only populated connectors are built.
  private addPogos(r: RouteResult): void {
    const pitch = typeof r.params.pogoPitch === 'number' ? r.params.pogoPitch : 2.54;
    for (const c of r.pogoConnectors) {
      if (!c.used) continue;
      const padFace = r.faces[c.female.face]!;
      const pinFace = r.faces[c.male.face]!;
      const female = this.housing(c, c.female, 0, -FEMALE_HEIGHT, this.materials.housingFemale, pitch);
      this.faceGroups[c.female.face]!.add(female);

      // the male side is modelled in the pad tile's frame, then carried rigidly by the pin tile
      const padToPin = poseMatrix(pinFace).invert().multiply(poseMatrix(padFace));
      const male = this.housing(c, c.female, -c.standoff - MALE_HEIGHT, -c.standoff, this.materials.housing, pitch);
      c.pairs.forEach((id, k) => {
        const q = r.pogoPairs[id]!;
        const length = c.standoff - FEMALE_HEIGHT;
        const pin = new THREE.Mesh(new THREE.CylinderGeometry(POGO_RADIUS, POGO_RADIUS, length, 12), this.materials.gold);
        pin.rotation.x = Math.PI / 2;
        pin.position.set(q.pad.pos[0], q.pad.pos[1], -FEMALE_HEIGHT - length / 2);
        male.add(pin);
        const net = c.pinNets[k] ?? null;
        // solder tails: up the riser and through the pin tile, and from the female housing through its tile
        const depth = Math.max(2 * this.wireRadius, q.riser - MALE_HEIGHT);
        this.faceGroups[c.male.face]!.add(tail(q.pin.pos, -depth, this.materials.gold));
        this.faceGroups[c.female.face]!.add(tail(q.pad.pos, 0, this.materials.gold));
        const pad = new THREE.Mesh(new THREE.CircleGeometry(POGO_RADIUS * 2, 16), net === null ? this.materials.gold : net === 'PWR' ? this.materials.pwr : this.materials.gnd);
        pad.position.set(q.pad.pos[0], q.pad.pos[1], -FEMALE_HEIGHT - LIFT);
        pad.rotation.x = Math.PI;
        female.add(pad);
      });
      male.matrixAutoUpdate = false;
      male.matrix.copy(padToPin);
      this.faceGroups[c.male.face]!.add(male);

      // riser: from the pin tile's underside up to the male housing's back
      const back = stadium(c.female.pos, c.female.dir, c.length, c.width).map((p) =>
        new THREE.Vector3(p[0], p[1], -c.standoff - MALE_HEIGHT).applyMatrix4(padToPin),
      );
      const foot = back.map((v) => new THREE.Vector3(v.x, v.y, 0));
      this.faceGroups[c.male.face]!.add(new THREE.Mesh(new ConvexGeometry([...back, ...foot]), this.materials.riser));
    }
  }
}
