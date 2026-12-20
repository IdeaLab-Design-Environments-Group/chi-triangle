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

function mulMat(a: Mat3, b: Mat3): Mat3 {
  const row = (i: 0 | 1 | 2): Vec3 => [
    a[i][0] * b[0][0] + a[i][1] * b[1][0] + a[i][2] * b[2][0],
    a[i][0] * b[0][1] + a[i][1] * b[1][1] + a[i][2] * b[2][1],
    a[i][0] * b[0][2] + a[i][1] * b[1][2] + a[i][2] * b[2][2],
  ];
  return [row(0), row(1), row(2)];
}

// Older results have no parent: every flap hangs from face 0.
export function parentOf(faces: readonly Face[], index: number): number {
  const face = faces[index]!;
  return face.parent ?? (face.hinge === null ? -1 : 0);
}

// Rotation about the face's own hinge line by t * foldAngle, in its flat frame.
function hingePose(face: Face, t: number): Pose {
  const hinge = face.hinge!;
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

// Pose of every face at fold fraction t: parent pose composed with the face's hinge rotation.
export function facePoses(faces: readonly Face[], t: number): Pose[] {
  const poses: (Pose | undefined)[] = faces.map(() => undefined);
  const pose = (i: number): Pose => {
    const known = poses[i];
    if (known !== undefined) return known;
    const face = faces[i]!;
    const parent = parentOf(faces, i);
    let result: Pose;
    if (face.hinge === null || parent < 0) {
      result = { rotation: face.rotation, offset: face.offset };
    } else {
      const up = pose(parent);
      const local = hingePose(face, t);
      const o = applyMat(up.rotation, local.offset);
      result = { rotation: mulMat(up.rotation, local.rotation), offset: [o[0] + up.offset[0], o[1] + up.offset[1], o[2] + up.offset[2]] };
    }
    poses[i] = result;
    return result;
  };
  return faces.map((_, i) => pose(i));
}

export function applyPose({ rotation, offset }: Pose, p: Vec2, z = 0): Vec3 {
  const q = applyMat(rotation, [p[0], p[1], z]);
  return [q[0] + offset[0], q[1] + offset[1], q[2] + offset[2]];
}

// z lifts the point off the face plane (wire side), along the face normal.
export function foldPoint(faces: readonly Face[], face: number, p: Vec2, t: number, z = 0): Vec3 {
  return applyPose(facePoses(faces, t)[face]!, p, z);
}

// Flat point to its pose at t = 1, using the face's own rotation/offset.
export function mapFlatToFolded(face: Face, p: Vec2, z = 0): Vec3 {
  const q = applyMat(face.rotation, [p[0], p[1], z]);
  return [q[0] + face.offset[0], q[1] + face.offset[1], q[2] + face.offset[2]];
}
