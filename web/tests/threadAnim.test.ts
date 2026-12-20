import { describe, expect, it } from 'vitest';
import { cablePoints, pathLength, cutPath, locate, stepMarks } from '../src/threadAnim';
import type { Face, ThreadCable, ThreadStep, Vec3 } from '../src/types';

const flatFace: Face = {
  id: 0, role: 'centre', flat: [[0, 0], [10, 0], [0, 10]], folded: [[0, 0, 0], [10, 0, 0], [0, 10, 0]],
  rotation: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], offset: [0, 0, 0], hinge: null, sides: [],
} as unknown as Face;

const step = (action: ThreadStep['action'], pos: [number, number], side: ThreadStep['side'] = null, face = 0): ThreadStep =>
  ({ action, label: '', at: { face, pos }, side, length: 0 });

const levels = { top: 2, bottom: -1 };

describe('cablePoints', () => {
  it('lays on its side, drops straight through a hole and lays on underneath', () => {
    const c: ThreadCable = {
      length: 0,
      steps: [step('solder', [0, 0], 'top'), step('lay', [3, 0], 'top'), step('pass', [3, 0]), step('lay', [3, 4], 'bottom'), step('solder', [3, 4], 'bottom')],
    };
    expect(cablePoints(c, [flatFace], levels)).toEqual([[0, 0, 2], [3, 0, 2], [3, 0, -1], [3, 4, -1]]);
  });

  it('starts underneath at a pad reached from below', () => {
    const c: ThreadCable = { length: 0, steps: [step('solder', [1, 1], 'bottom'), step('lay', [2, 1], 'bottom'), step('solder', [2, 1], 'bottom')] };
    expect(cablePoints(c, [flatFace], levels)).toEqual([[1, 1, -1], [2, 1, -1]]);
  });
});

describe('cutPath', () => {
  const path: Vec3[] = [[0, 0, 0], [3, 0, 0], [3, 4, 0]];
  it('measures and cuts a polyline at a length along it', () => {
    expect(pathLength(path)).toBeCloseTo(7);
    expect(cutPath(path, 0)).toEqual([[0, 0, 0]]);
    expect(cutPath(path, 5)).toEqual([[0, 0, 0], [3, 0, 0], [3, 2, 0]]);
    expect(cutPath(path, 99)).toEqual(path);
  });
});

describe('locate', () => {
  it('finds the cable and how far along it a running length falls', () => {
    expect(locate([4, 6], 0)).toEqual({ cable: 0, along: 0 });
    expect(locate([4, 6], 5)).toEqual({ cable: 1, along: 1 });
    expect(locate([4, 6], 50)).toEqual({ cable: 1, along: 6 });
    expect(locate([], 3)).toEqual({ cable: -1, along: 0 });
  });
});

describe('stepMarks', () => {
  it('gives the length along the cable at which each step is reached', () => {
    const c: ThreadCable = {
      length: 0,
      steps: [step('solder', [0, 0], 'top'), step('lay', [3, 0], 'top'), step('pass', [3, 0]), step('lay', [3, 4], 'bottom'), step('solder', [3, 4], 'bottom')],
    };
    const marks = stepMarks(c, [flatFace], levels);
    [0, 3, 6, 10, 10].forEach((m, i) => expect(marks[i]).toBeCloseTo(m));
  });
});
