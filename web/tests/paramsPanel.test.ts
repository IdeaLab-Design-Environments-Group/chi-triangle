import { describe, expect, it } from 'vitest';
import { emptySeams, jointName, paramsFromResult } from '../src/paramsPanel';

describe('paramsFromResult', () => {
  it('picks the tunable keys and fills defaults', () => {
    expect(paramsFromResult({ L: 80, wirePitch: 3 })).toMatchObject({ L: 80, wHinge: 30, wConnector: 10 });
    expect(paramsFromResult({ wConnector: 12 }).wConnector).toBe(12);
  });
});

describe('paramsFromResult pin counts', () => {
  it('keeps per-seam pin counts and defaults to 2', () => {
    expect(paramsFromResult({ pogoPins: [2, 4, 5, 3, 2, 5] }).pogoPins).toEqual([2, 4, 5, 3, 2, 5]);
    expect(paramsFromResult({}).pogoPins).toEqual([2, 2, 2, 2, 2, 2]);
    expect(paramsFromResult({ pogoPins: [2, 4, 5] }).pogoPins).toEqual([2, 2, 2, 2, 2, 2]);
  });
});

describe('jointName', () => {
  it('names the three seams, then the three hinges', () => {
    expect([0, 1, 2, 3, 4, 5].map(jointName)).toEqual(['seam 1', 'seam 2', 'seam 3', 'hinge 1', 'hinge 2', 'hinge 3']);
  });
});

describe('emptySeams', () => {
  it('lists seams with no connector, 0-based', () => {
    const c = (seam: number) => ({ seam }) as never;
    expect(emptySeams([c(0), c(2), c(0)], 3)).toEqual([1]);
    expect(emptySeams([], 3)).toEqual([0, 1, 2]);
  });
});

describe('sizes from parts', () => {
  it('sends no sizes the footprints and cable decide', () => {
    const p = paramsFromResult({ wirePitch: 3, pogoPitch: 2, holeDiameter: 1 });
    expect(p).not.toHaveProperty('wirePitch');
    expect(p).not.toHaveProperty('pogoPitch');
  });
});
