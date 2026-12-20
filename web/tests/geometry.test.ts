import { describe, expect, it } from 'vitest';
import { easeToward, heightAbove, insetTriangle, magnetOffset, ribbon, stadium, toLocal } from '../src/geometry';
import { foldPoint } from '../src/fold';
import type { Vec2 } from '../src/types';
import { sample } from './helpers';

function distToLine(p: Vec2, a: Vec2, b: Vec2): number {
  const dx = b[0] - a[0];
  const dy = b[1] - a[1];
  return Math.abs(dx * (p[1] - a[1]) - dy * (p[0] - a[0])) / Math.hypot(dx, dy);
}

describe('insetTriangle', () => {
  const tri: readonly [Vec2, Vec2, Vec2] = [[0, 0], [60, 0], [30, 51.96152422706632]];

  it('moves every edge inward by the gap', () => {
    const inner = insetTriangle(tri, 0.8);
    for (let k = 0; k < 3; k++) {
      const a = tri[k]!;
      const b = tri[(k + 1) % 3]!;
      const ia = inner[k]!;
      const ib = inner[(k + 1) % 3]!;
      expect(distToLine(ia, a, b)).toBeCloseTo(0.8, 9);
      expect(distToLine(ib, a, b)).toBeCloseTo(0.8, 9);
    }
  });

  it('works for a scalene triangle', () => {
    const t: readonly [Vec2, Vec2, Vec2] = [[0, 0], [10, 0], [2, 7]];
    const inner = insetTriangle(t, 0.5);
    expect(distToLine(inner[0], t[0], t[1])).toBeCloseTo(0.5, 9);
    expect(distToLine(inner[1], t[1], t[2])).toBeCloseTo(0.5, 9);
    expect(distToLine(inner[2], t[2], t[0])).toBeCloseTo(0.5, 9);
  });

  it('returns the triangle unchanged for a zero gap', () => {
    insetTriangle(tri, 0).forEach((p, i) => {
      expect(p[0]).toBeCloseTo(tri[i]![0], 12);
      expect(p[1]).toBeCloseTo(tri[i]![1], 12);
    });
  });
});

describe('ribbon', () => {
  it('is a quad of the given width around the segment', () => {
    const q = ribbon([0, 0], [4, 0], 0.6);
    expect(q).toEqual([[0, -0.3], [4, -0.3], [4, 0.3], [0, 0.3]]);
  });

  it('returns null for a zero-length segment', () => {
    expect(ribbon([1, 1], [1, 1], 0.6)).toBeNull();
  });
});

describe('easeToward', () => {
  it('closes a fixed share of the gap and snaps when close', () => {
    expect(easeToward(0, 1, 0.05)).toBeCloseTo(0.05, 12);
    expect(easeToward(0.9999, 1, 0.05)).toBe(1);
    expect(easeToward(1, 0, 0.5)).toBeCloseTo(0.5, 12);
  });

  it('reaches the target within a few hundred frames', () => {
    let t = 0;
    let frames = 0;
    while (t !== 1 && frames < 1000) {
      t = easeToward(t, 1, 0.05);
      frames++;
    }
    expect(t).toBe(1);
    expect(frames).toBeLessThan(300);
  });
});

describe('toLocal', () => {
  it('inverts a face pose, lift included', () => {
    for (const f of sample.faces) {
      for (const z of [-2.5, 0, 1.5]) {
        const p = f.flat[1];
        const q = toLocal(f, foldPoint(f, p, 1, z));
        expect(q[0]).toBeCloseTo(p[0], 9);
        expect(q[1]).toBeCloseTo(p[1], 9);
        expect(q[2]).toBeCloseTo(z, 9);
      }
    }
  });

  it('puts each pin root standoff under its pad tile and over its riser foot', () => {
    for (const q of sample.pogoPairs) {
      const c = sample.pogoConnectors[q.connector]!;
      const onPad = toLocal(sample.faces[q.pad.face]!, q.base3d);
      expect(onPad[0]).toBeCloseTo(q.pad.pos[0], 9);
      expect(onPad[1]).toBeCloseTo(q.pad.pos[1], 9);
      expect(onPad[2]).toBeCloseTo(-c.standoff, 9);
      const onPin = toLocal(sample.faces[q.pin.face]!, q.base3d);
      expect(onPin[0]).toBeCloseTo(q.pin.pos[0], 9);
      expect(onPin[2]).toBeCloseTo(-q.riser, 9);
    }
  });
});

describe('stadium', () => {
  it('spans the housing length along dir and its width across', () => {
    const pts = stadium([10, 5], [0, 1], 12, 4, 8);
    const along = pts.map((p) => p[1] - 5);
    const across = pts.map((p) => p[0] - 10);
    expect(Math.max(...along)).toBeCloseTo(6, 9);
    expect(Math.min(...along)).toBeCloseTo(-6, 9);
    expect(Math.max(...across)).toBeCloseTo(2, 9);
    expect(Math.min(...across)).toBeCloseTo(-2, 9);
  });

  it('is a closed outline without repeated points', () => {
    const pts = stadium([0, 0], [1, 0], 10, 4, 6);
    expect(pts).toHaveLength(2 * 7);
    for (let i = 0; i < pts.length; i++) {
      const a = pts[i]!;
      const b = pts[(i + 1) % pts.length]!;
      expect(Math.hypot(a[0] - b[0], a[1] - b[1])).toBeGreaterThan(1e-6);
    }
  });
});

describe('magnetOffset', () => {
  it('centres each magnet in the housing end beyond the pin row', () => {
    // 2 pins at 2.54, housing ends 4 mm long
    expect(magnetOffset(2.54 + 8, 2, 2.54)).toBeCloseTo(1.27 + 2, 12);
    expect(magnetOffset(4 * 2.5 + 6, 5, 2.5)).toBeCloseTo(5 + 1.5, 12);
  });
});

describe('heightAbove', () => {
  it('recovers the lift of a folded point off its face', () => {
    for (const f of sample.faces) {
      for (const z of [-2, 0, 1.5]) {
        expect(heightAbove(f, foldPoint(f, f.flat[0], 1, z))).toBeCloseTo(z, 9);
        expect(heightAbove(f, foldPoint(f, [f.flat[1][0] * 0.5 + f.flat[2][0] * 0.5, f.flat[1][1] * 0.5 + f.flat[2][1] * 0.5], 1, z))).toBeCloseTo(z, 9);
      }
    }
  });
});
