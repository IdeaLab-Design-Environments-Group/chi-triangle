import { describe, expect, it } from 'vitest';
import { facePoses, foldPoint, mapFlatToFolded, parentOf } from '../src/fold';
import type { Pose } from '../src/fold';
import type { Face } from '../src/types';
import { cubeFaces } from './cube';
import { sample } from './helpers';

const TOL = 1e-9;

function expectClose(a: readonly number[], b: readonly number[], tol = TOL): void {
  expect(a).toHaveLength(b.length);
  a.forEach((v, i) => expect(Math.abs(v - b[i]!)).toBeLessThan(tol));
}

describe('foldPoint', () => {
  it('is flat (x, y, 0) at t=0 for every face', () => {
    sample.faces.forEach((f, i) => {
      for (const p of f.flat) expectClose(foldPoint(sample.faces, i, p, 0), [p[0], p[1], 0]);
    });
  });

  it('matches rotation/offset at t=1 for every corner', () => {
    sample.faces.forEach((f, k) => {
      f.flat.forEach((p, i) => expectClose(foldPoint(sample.faces, k, p, 1), f.folded[i]!));
    });
  });

  it('leaves the centre face unchanged for all t', () => {
    const c = sample.faces.findIndex((f) => f.role === 'centre');
    const centre = sample.faces[c]!;
    for (const t of [0, 0.25, 0.5, 1]) {
      centre.flat.forEach((p, i) => expectClose(foldPoint(sample.faces, c, p, t), centre.folded[i]!));
    }
  });

  it('keeps hinge points fixed for all t', () => {
    sample.faces.forEach((f, k) => {
      if (!f.hinge) return;
      for (const t of [0.3, 0.7, 1]) {
        expectClose(foldPoint(sample.faces, k, f.hinge.a, t), [f.hinge.a[0], f.hinge.a[1], 0]);
        expectClose(foldPoint(sample.faces, k, f.hinge.b, t), [f.hinge.b[0], f.hinge.b[1], 0]);
      }
    });
  });

  it('preserves edge lengths at an intermediate fold', () => {
    sample.faces.forEach((f, k) => {
      const q = f.flat.map((p) => foldPoint(sample.faces, k, p, 0.4));
      for (let i = 0; i < f.flat.length; i++) {
        const a = f.flat[i]!;
        const b = f.flat[(i + 1) % f.flat.length]!;
        const flatLen = Math.hypot(b[0] - a[0], b[1] - a[1]);
        const c = q[i]!;
        const d = q[(i + 1) % q.length]!;
        expect(Math.hypot(d[0] - c[0], d[1] - c[1], d[2] - c[2])).toBeCloseTo(flatLen, 9);
      }
    });
  });

  it('applies the wire lift along the face normal', () => {
    const f = sample.faces[1]!;
    const base = foldPoint(sample.faces, 1, f.flat[0]!, 1);
    const lifted = foldPoint(sample.faces, 1, f.flat[0]!, 1, 2);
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

const expectPose = (p: Pose, rotation: Face['rotation'], offset: Face['offset'], tol = 1e-9): void => {
  p.rotation.forEach((row, i) => expectClose(row, rotation[i]!, tol));
  expectClose(p.offset, offset, tol);
};

const IDENTITY: Face['rotation'] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

describe('parentOf', () => {
  it('reads parent when present', () => {
    expect(cubeFaces.map((_, i) => parentOf(cubeFaces, i))).toEqual([-1, 0, 1, 2, 0, 0]);
  });

  it('hangs every flap from face 0 in older results', () => {
    const old = sample.faces.map(({ parent: _parent, ...f }) => f);
    expect(old.map((_, i) => parentOf(old, i))).toEqual([-1, 0, 0, 0]);
  });
});

describe('facePoses', () => {
  it('returns one pose per face', () => {
    expect(facePoses(cubeFaces, 0.5)).toHaveLength(cubeFaces.length);
  });

  it('is identity for every face at t=0', () => {
    for (const p of facePoses(cubeFaces, 0)) expectPose(p, IDENTITY, [0, 0, 0]);
  });

  it('equals each face rotation/offset at t=1 down a nested chain', () => {
    facePoses(cubeFaces, 1).forEach((p, i) => expectPose(p, cubeFaces[i]!.rotation, cubeFaces[i]!.offset, 1e-9));
  });

  it('gives the sample tetrahedron the same poses with or without parent', () => {
    const explicit = sample.faces.map((f, i) => ({ ...f, parent: i === 0 ? -1 : 0 }));
    for (const t of [0, 0.3, 1]) {
      const a = facePoses(sample.faces, t);
      const b = facePoses(explicit, t);
      a.forEach((p, i) => expectPose(p, b[i]!.rotation, b[i]!.offset));
    }
  });

  it('keeps a grandchild attached to its parent at an intermediate fold', () => {
    for (const t of [0.25, 0.6]) {
      const shared = cubeFaces[2]!.hinge!;
      for (const p of [shared.a, shared.b]) expectClose(foldPoint(cubeFaces, 2, p, t), foldPoint(cubeFaces, 1, p, t));
    }
  });
});

describe('cube fold', () => {
  it('lands every corner on its folded corner at t=1', () => {
    cubeFaces.forEach((f, k) => f.flat.forEach((p, i) => expectClose(foldPoint(cubeFaces, k, p, 1), f.folded[i]!, 1e-6)));
  });

  it('closes the cube: every folded corner is a cube vertex', () => {
    for (const f of cubeFaces) for (const q of f.folded) for (const v of q) expect([0, 10]).toContain(Math.round(v));
  });
});
