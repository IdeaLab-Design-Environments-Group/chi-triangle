import { describe, expect, it } from 'vitest';
import { easeToward, heightAbove, hingeArc, insetTriangle, magnetOffset, roundCorners, stadium, toLocal, wireChains, padOutline, cableSizes, bumpOver, bodyOutline } from '../src/geometry';
import { foldPoint } from '../src/fold';
import type { Segment, Vec2, Vec3 } from '../src/types';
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

const seg = (kind: Segment['kind'], a: Vec2, b: Vec2, side: Segment['side'], face = 0): Segment => ({
  kind,
  side,
  a: { face, pos: a },
  b: { face, pos: b },
});
const LEVELS = { top: 1.8, bottom: -0.3 };

function samePoint(p: Vec3, q: Vec3): boolean {
  return Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < 1e-9;
}

describe('wireChains', () => {
  it('joins a stitch into one wire: along the top, down through the hole, along the bottom', () => {
    // listed out of order and reversed, as the export may give them
    const chains = wireChains(
      [seg('run', [9, 0], [4, 0], 'bottom'), seg('through', [4, 0], [4, 0], null), seg('pad', [0, 0], [4, 0], 'top')],
      0,
      LEVELS,
    );
    expect(chains).toHaveLength(1);
    const c = chains[0]!;
    const forward: Vec3[] = [[0, 0, 1.8], [4, 0, 1.8], [4, 0, -0.3], [9, 0, -0.3]];
    const want = samePoint(c[0]!, forward[0]!) ? forward : [...forward].reverse();
    expect(c).toHaveLength(4);
    c.forEach((p, i) => expect(samePoint(p, want[i]!)).toBe(true));
  });

  it('splits at a branch so every chain ends at a junction or a free end', () => {
    const chains = wireChains(
      [seg('run', [0, 0], [5, 0], 'top'), seg('run', [5, 0], [9, 0], 'top'), seg('run', [5, 0], [5, 6], 'top')],
      0,
      LEVELS,
    );
    expect(chains).toHaveLength(3);
    for (const c of chains) expect(c.some((p) => samePoint(p, [5, 0, 1.8]))).toBe(true);
  });

  it('keeps only its own face and skips hinge and pogo links', () => {
    const chains = wireChains(
      [seg('run', [0, 0], [5, 0], 'top', 1), seg('hinge', [0, 0], [1, 0], 'top'), seg('pogo', [0, 0], [0, 0], null)],
      0,
      LEVELS,
    );
    expect(chains).toEqual([]);
  });
});

describe('roundCorners', () => {
  const path: Vec3[] = [[0, 0, 0], [10, 0, 0], [10, 10, 0]];

  it('keeps the ends and leaves straight paths alone', () => {
    const r = roundCorners(path, 1, 6);
    expect(samePoint(r[0]!, path[0]!)).toBe(true);
    expect(samePoint(r[r.length - 1]!, path[2]!)).toBe(true);
    expect(roundCorners([[0, 0, 0], [4, 0, 0], [9, 0, 0]], 1, 6)).toHaveLength(3);
  });

  it('replaces a sharp corner by an arc that stays within the radius of it', () => {
    const r = roundCorners(path, 1, 6);
    expect(r.some((p) => samePoint(p, [10, 0, 0]))).toBe(false);
    for (const p of r.slice(1, -1)) expect(Math.hypot(p[0] - 10, p[1], p[2])).toBeLessThanOrEqual(1 + 1e-9);
    // no turn sharper than the corner split into steps
    for (let i = 1; i < r.length - 1; i++) {
      const u = r[i]!.map((v, k) => v - r[i - 1]![k]!);
      const w = r[i + 1]!.map((v, k) => v - r[i]![k]!);
      const cos = (u[0]! * w[0]! + u[1]! * w[1]! + u[2]! * w[2]!) / (Math.hypot(...u) * Math.hypot(...w));
      expect(cos).toBeGreaterThan(Math.cos(Math.PI / 2 / 3));
    }
  });

  it('shrinks the arc on short legs so it never overshoots a neighbour', () => {
    const r = roundCorners([[0, 0, 0], [0.4, 0, 0], [0.4, 5, 0]], 1, 6);
    for (const p of r) expect(p[0]).toBeLessThanOrEqual(0.4 + 1e-9);
    expect(r[1]![0]).toBeGreaterThanOrEqual(0);
  });
});

describe('hingeArc', () => {
  const close = (p: Vec3, q: Vec3): void => p.forEach((v, i) => expect(v).toBeCloseTo(q[i]!, 9));

  it('is straight across a flat hinge', () => {
    const arc = hingeArc([0, 0, 0], [0, 0, 1], [0, 0, 0], [0, 0, 1], 1.9, 8);
    for (const p of arc) close(p, [0, 0, 1.9]);
  });

  it('wraps around the hinge line at the cable level, ending on each face', () => {
    const arc = hingeArc([0, 0, 0], [0, 0, 1], [0, 0, 0], [1, 0, 0], 1.9, 8);
    close(arc[0]!, [0, 0, 1.9]);
    close(arc[arc.length - 1]!, [1.9, 0, 0]);
    for (const p of arc) expect(Math.hypot(...p)).toBeCloseTo(1.9, 9);
  });

  it('wraps on the inside for an underside cable', () => {
    const arc = hingeArc([0, 0, 0], [0, 0, 1], [0, 0, 0], [1, 0, 0], -0.4, 8);
    close(arc[0]!, [0, 0, -0.4]);
    close(arc[arc.length - 1]!, [-0.4, 0, 0]);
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

describe('padOutline', () => {
  it('turns each pad with its part', () => {
    const c = { pos: [0, 0] as Vec2, axis: [0, 1] as Vec2, body: [4, 2] as Vec2 };
    const pad = padOutline(c, { pos: [0, 1.7] as Vec2, size: [1.4, 1.7] as Vec2 });
    const xs = pad.map((p) => p[0]);
    expect(Math.max(...xs) - Math.min(...xs)).toBeCloseTo(1.7);
  });
});

describe('cableSizes', () => {
  it('reads the cable and hole diameters the solver used', () => {
    expect(cableSizes({ cableDiameter: 1.44, holeDiameter: 1.64 })).toEqual({ wireRadius: 0.72, holeRadius: 0.82 });
  });

  it('falls back when an old result has no sizes', () => {
    const s = cableSizes({});
    expect(s.wireRadius).toBeGreaterThan(0);
    expect(s.holeRadius).toBeGreaterThan(s.wireRadius);
  });
});

describe('bumpOver', () => {
  const under: Vec3[][] = [[[10, -10, 2], [10, 10, 2]]];

  it('lifts a crossing cable over the one beneath, away from the tile', () => {
    const path = bumpOver([[0, 0, 2], [20, 0, 2]], under, 1.6, 3);
    const top = Math.max(...path.map((p) => p[2]));
    expect(top).toBeCloseTo(3.6);
    const peak = path.find((p) => p[2] > 3.5)!;
    expect(peak[0]).toBeCloseTo(10);
    expect(path[0]).toEqual([0, 0, 2]);
    expect(path[path.length - 1]).toEqual([20, 0, 2]);
  });

  it('bumps downward under the tile', () => {
    const below = bumpOver([[0, 0, -2], [20, 0, -2]], [[[10, -10, -2], [10, 10, -2]]], 1.6, 3);
    expect(Math.min(...below.map((p) => p[2]))).toBeCloseTo(-3.6);
  });

  it('leaves a cable that crosses nothing, or a cable on the other side, unchanged', () => {
    expect(bumpOver([[0, 5, 2], [8, 5, 2]], under, 1.6, 3)).toEqual([[0, 5, 2], [8, 5, 2]]);
    expect(bumpOver([[0, 0, -2], [20, 0, -2]], under, 1.6, 3)).toEqual([[0, 0, -2], [20, 0, -2]]);
  });
});

describe('bodyOutline', () => {
  const local = (c: { pos: Vec2; axis: Vec2 }, p: Vec2): Vec2 => {
    const d: Vec2 = [p[0] - c.pos[0], p[1] - c.pos[1]];
    return [d[0] * c.axis[0] + d[1] * c.axis[1], -d[0] * c.axis[1] + d[1] * c.axis[0]];
  };

  it('spans an LED package between its pads only, leaving the pads bare', () => {
    const c = {
      kind: 'led' as const, pos: [5, 5] as Vec2, axis: [0, 1] as Vec2, body: [5.2, 2.2] as Vec2,
      pads: [{ pos: [5, 3.3] as Vec2, size: [1.4, 1.7] as Vec2, round: false }, { pos: [5, 6.7] as Vec2, size: [1.4, 1.7] as Vec2, round: false }],
    };
    const pts = bodyOutline(c).map((p) => local(c, p));
    expect(Math.min(...pts.map((p) => p[0]))).toBeCloseTo(-1.0);
    expect(Math.max(...pts.map((p) => p[0]))).toBeCloseTo(1.0);
    expect(Math.max(...pts.map((p) => p[1]))).toBeCloseTo(0.85);
  });

  it('runs a holder from the inner edge of its + tab to the far end of the footprint', () => {
    const c = {
      kind: 'battery' as const, pos: [0, 0] as Vec2, axis: [1, 0] as Vec2, body: [25.73, 16.04] as Vec2,
      pads: [{ pos: [-11.45, 0] as Vec2, size: [2.5, 6] as Vec2, round: false }, { pos: [0, 0] as Vec2, size: [17.8, 17.8] as Vec2, round: true }],
    };
    const pts = bodyOutline(c).map((p) => local(c, p));
    expect(Math.min(...pts.map((p) => p[0]))).toBeCloseTo(-10.2);
    expect(Math.max(...pts.map((p) => p[0]))).toBeCloseTo(12.865);
    expect(Math.max(...pts.map((p) => p[1]))).toBeCloseTo(8.02);
  });
});
