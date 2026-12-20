import { describe, expect, it } from 'vitest';
import { drilledHoles } from '../src/info';
import type { Hole } from '../src/types';

const hole = (net: Hole['net'], through: boolean): Hole => ({ id: 0, face: 0, pos: [0, 0], net, through });

describe('drilledHoles', () => {
  it('counts only holes a cable goes through, not ones it lies over', () => {
    expect(drilledHoles([hole('PWR', true), hole('GND', false), hole(null, false), hole('GND', true)])).toBe(2);
    expect(drilledHoles([])).toBe(0);
  });
});
