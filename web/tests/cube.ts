import type { Face, Mat3, Vec2, Vec3 } from '../src/types';

const S = 10;
const Q = Math.PI / 2;

interface Spec {
  parent: number;
  box: readonly [number, number, number, number];  // x0, y0, x1, y1
  hingeSide: number;
  place: (p: Vec2) => Vec3;  // where each flat point lands on the cube
}

// Cross net of a 10 mm cube: root, a chain of three below it, one on each side.
const specs: readonly Spec[] = [
  { parent: -1, box: [0, 0, S, S], hingeSide: -1, place: ([x, y]) => [x, y, 0] },
  { parent: 0, box: [0, S, S, 2 * S], hingeSide: 0, place: ([x, y]) => [x, S, y - S] },
  { parent: 1, box: [0, 2 * S, S, 3 * S], hingeSide: 0, place: ([x, y]) => [x, 3 * S - y, S] },
  { parent: 2, box: [0, 3 * S, S, 4 * S], hingeSide: 0, place: ([x, y]) => [x, 0, 4 * S - y] },
  { parent: 0, box: [-S, 0, 0, S], hingeSide: 1, place: ([x, y]) => [0, y, -x] },
  { parent: 0, box: [S, 0, 2 * S, S], hingeSide: 3, place: ([x, y]) => [S, y, x - S] },
];

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

function cubeFace(id: number, spec: Spec, withParent: boolean): Face {
  const [x0, y0, x1, y1] = spec.box;
  const flat: Vec2[] = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
  const o = spec.place([0, 0]);
  const cx = sub(spec.place([1, 0]), o);
  const cy = sub(spec.place([0, 1]), o);
  const cz = cross(cx, cy);
  const rotation: Mat3 = [[cx[0], cy[0], cz[0]], [cx[1], cy[1], cz[1]], [cx[2], cy[2], cz[2]]];
  const k = spec.hingeSide;
  const face: Face = {
    id,
    role: spec.parent < 0 ? 'centre' : 'flap',
    flat,
    folded: flat.map(spec.place),
    rotation,
    offset: o,
    // seam partners are not needed by the fold
    sides: flat.map((_, j) => ({ kind: j === k ? 'hinge' : 'seam', partnerFace: j === k ? spec.parent : id, partnerSide: 0 })),
    hinge: k < 0 ? null : { side: k, a: flat[k]!, b: flat[(k + 1) % 4]!, foldAngle: Q },
  };
  return withParent ? { ...face, parent: spec.parent } : face;
}

export const cubeFaces: readonly Face[] = specs.map((s, i) => cubeFace(i, s, true));
