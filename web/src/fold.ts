import type { Face, Mat3, Vec2, Vec3 } from './types';

export interface Pose {
  rotation: Mat3;
  offset: Vec3;
}

function rodrigues(axis: Vec3, angle: number): Mat3 {
  const [kx, ky, kz] = axis;
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const v = 1 - c;
  return [
    [c + kx * kx * v, kx * ky * v - kz * s, kx * kz * v + ky * s],
    [ky * kx * v + kz * s, c + ky * ky * v, ky * kz * v - kx * s],
    [kz * kx * v - ky * s, kz * ky * v + kx * s, c + kz * kz * v],
  ];
}

export function applyMat(m: Mat3, p: Vec3): Vec3 {
  return [
    m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2],
    m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2],
    m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2],
  ];
}

// Pose of a face at fold fraction t; the centre face never moves.
export function facePose(face: Face, t: number): Pose {
  const hinge = face.hinge;
  if (hinge === null) return { rotation: face.rotation, offset: face.offset };
  const dx = hinge.b[0] - hinge.a[0];
  const dy = hinge.b[1] - hinge.a[1];
  const len = Math.hypot(dx, dy);
  const rotation = rodrigues([dx / len, dy / len, 0], t * hinge.foldAngle);
  const pivot: Vec3 = [hinge.a[0], hinge.a[1], 0];
  const rotated = applyMat(rotation, pivot);
  return {
    rotation,
    offset: [pivot[0] - rotated[0], pivot[1] - rotated[1], pivot[2] - rotated[2]],
  };
}

// z lifts the point off the face plane (wire side), along the face normal.
export function foldPoint(face: Face, p: Vec2, t: number, z = 0): Vec3 {
  const { rotation, offset } = facePose(face, t);
  const q = applyMat(rotation, [p[0], p[1], z]);
  return [q[0] + offset[0], q[1] + offset[1], q[2] + offset[2]];
}

// Flat point to its pose at t = 1, using the face's own rotation/offset.
export function mapFlatToFolded(face: Face, p: Vec2, z = 0): Vec3 {
  const q = applyMat(face.rotation, [p[0], p[1], z]);
  return [q[0] + face.offset[0], q[1] + face.offset[1], q[2] + face.offset[2]];
}
