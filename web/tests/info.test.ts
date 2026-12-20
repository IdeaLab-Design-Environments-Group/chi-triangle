import { describe, expect, it } from 'vitest';
import { countSegments, drilledHoles } from '../src/info';
import type { Hole, Segment } from '../src/types';

const hole = (net: Hole['net'], through: boolean): Hole => ({ id: 0, face: 0, pos: [0, 0], net, through });

describe('drilledHoles', () => {
  it('counts only holes a cable goes through, not ones it lies over', () => {
    expect(drilledHoles([hole('PWR', true), hole('GND', false), hole(null, false), hole('GND', true)])).toBe(2);
    expect(drilledHoles([])).toBe(0);
  });
});

describe('countSegments', () => {
  it('counts one kind across both nets', () => {
    const seg = (kind: Segment['kind']): Segment => ({ kind, side: null, a: { face: 0, pos: [0, 0] }, b: { face: 1, pos: [0, 0] } });
    const nets = [
      { segments: [seg('inside'), seg('hinge'), seg('run')] },
      { segments: [seg('inside')] },
    ];
    expect(countSegments(nets, 'inside')).toBe(2);
    expect(countSegments(nets, 'hinge')).toBe(1);
    expect(countSegments([], 'pogo')).toBe(0);
  });
});
