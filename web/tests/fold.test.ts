import { describe, expect, it } from 'vitest';
import { foldPoint, mapFlatToFolded } from '../src/fold';
import { sample } from './helpers';

const TOL = 1e-9;

function expectClose(a: readonly number[], b: readonly number[], tol = TOL): void {
  expect(a).toHaveLength(b.length);
  a.forEach((v, i) => expect(Math.abs(v - b[i]!)).toBeLessThan(tol));
}

describe('foldPoint', () => {
  it('is flat (x, y, 0) at t=0 for every face', () => {
    for (const f of sample.faces) {
      if (f.role === 'centre') continue;
      for (const p of f.flat) expectClose(foldPoint(f, p, 0), [p[0], p[1], 0]);
    }
  });

  it('matches rotation/offset at t=1 for every corner', () => {
    for (const f of sample.faces) {
      f.flat.forEach((p, i) => expectClose(foldPoint(f, p, 1), f.folded[i]!));
    }
  });

  it('leaves the centre face unchanged for all t', () => {
    const centre = sample.faces.find((f) => f.role === 'centre')!;
    for (const t of [0, 0.25, 0.5, 1]) {
      centre.flat.forEach((p, i) => expectClose(foldPoint(centre, p, t), centre.folded[i]!));
    }
  });

  it('keeps hinge points fixed for all t', () => {
    for (const f of sample.faces) {
      if (!f.hinge) continue;
      for (const t of [0.3, 0.7, 1]) {
        expectClose(foldPoint(f, f.hinge.a, t), [f.hinge.a[0], f.hinge.a[1], 0]);
        expectClose(foldPoint(f, f.hinge.b, t), [f.hinge.b[0], f.hinge.b[1], 0]);
      }
    }
  });

  it('preserves edge lengths at an intermediate fold', () => {
    for (const f of sample.faces) {
      const q = f.flat.map((p) => foldPoint(f, p, 0.4));
      for (let i = 0; i < 3; i++) {
        const a = f.flat[i]!;
        const b = f.flat[(i + 1) % 3]!;
        const flatLen = Math.hypot(b[0] - a[0], b[1] - a[1]);
        const c = q[i]!;
        const d = q[(i + 1) % 3]!;
        expect(Math.hypot(d[0] - c[0], d[1] - c[1], d[2] - c[2])).toBeCloseTo(flatLen, 9);
      }
    }
  });

  it('applies the wire lift along the face normal', () => {
    const f = sample.faces[1]!;
    const base = foldPoint(f, f.flat[0], 1);
    const lifted = foldPoint(f, f.flat[0], 1, 2);
    expect(Math.hypot(lifted[0] - base[0], lifted[1] - base[1], lifted[2] - base[2])).toBeCloseTo(2, 9);
  });
});

describe('mapFlatToFolded', () => {
  it('matches faces[f].folded corners', () => {
    for (const f of sample.faces) {
      f.flat.forEach((p, i) => expectClose(mapFlatToFolded(f, p), f.folded[i]!));
    }
  });

  it('brings the three flap apexes together', () => {
    const apexes = sample.faces.filter((f) => f.role === 'flap').map((f) => f.folded[0]!);
    expectClose(apexes[0]!, apexes[1]!, 1e-6);
    expectClose(apexes[0]!, apexes[2]!, 1e-6);
  });
});
