import type { Face, Vec2, Vec3 } from './types';

export type Tri = readonly [Vec2, Vec2, Vec2];

const SNAP = 1e-3;

// Shrinking about the incentre moves every edge inward by the same distance.
export function insetTriangle(tri: Tri, gap: number): Tri {
  const [a, b, c] = tri;
  const la = Math.hypot(b[0] - c[0], b[1] - c[1]);
  const lb = Math.hypot(c[0] - a[0], c[1] - a[1]);
  const lc = Math.hypot(a[0] - b[0], a[1] - b[1]);
  const perimeter = la + lb + lc;
  const centre: Vec2 = [
    (la * a[0] + lb * b[0] + lc * c[0]) / perimeter,
    (la * a[1] + lb * b[1] + lc * c[1]) / perimeter,
  ];
  const area = Math.abs((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])) / 2;
  const scale = Math.max(0, 1 - gap / ((2 * area) / perimeter));
  const shrink = (p: Vec2): Vec2 => [centre[0] + (p[0] - centre[0]) * scale, centre[1] + (p[1] - centre[1]) * scale];
  return [shrink(a), shrink(b), shrink(c)];
}

// Flat strip of the given width along a->b, corners counter-clockwise.
export function ribbon(a: Vec2, b: Vec2, width: number): readonly [Vec2, Vec2, Vec2, Vec2] | null {
  const dx = b[0] - a[0];
  const dy = b[1] - a[1];
  const len = Math.hypot(dx, dy);
  if (len === 0) return null;
  const nx = (-dy / len) * (width / 2);
  const ny = (dx / len) * (width / 2);
  return [
    [a[0] - nx, a[1] - ny],
    [b[0] - nx, b[1] - ny],
    [b[0] + nx, b[1] + ny],
    [a[0] + nx, a[1] + ny],
  ];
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
