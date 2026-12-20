import { describe, expect, it } from 'vitest';
import { cablePath, stepText } from '../src/threading';
import type { ThreadCable, ThreadStep } from '../src/types';

const step = (action: ThreadStep['action'], label: string, side: ThreadStep['side'] = null, length = 0, pos: [number, number] = [0, 0]): ThreadStep =>
  ({ action, label, at: { face: 0, pos }, side, length });

describe('stepText', () => {
  it('says what to do at each step', () => {
    expect(stepText(step('solder', 'BT1 PWR pad'))).toBe('solder to BT1 PWR pad');
    expect(stepText(step('lay', 'hole 4 (top)', 'top', 7.44))).toBe('lay on top to hole 4 (top), 7.4 mm');
    expect(stepText(step('lay', 'hole 4 (underside)', 'bottom', 3))).toBe('lay underneath to hole 4 (underside), 3.0 mm');
    expect(stepText(step('pass', 'hole 4 (top)'))).toBe('pull through to hole 4 (top)');
    expect(stepText(step('pogo', 'hinge 1 pin 2 (female)'))).toBe('cross on hinge 1 pin 2 (female)');
    expect(stepText(step('end', 'hole 9 (top)'))).toBe('tie off at hole 9 (top)');
  });
});

describe('cablePath', () => {
  it('lists the points a cable visits on each face, breaking where it crosses a pogo pin', () => {
    const cable: ThreadCable = {
      length: 5,
      steps: [step('solder', 'a', null, 0, [0, 0]), step('lay', 'h', 'top', 5, [3, 4]), step('pass', 'h', null, 0, [3, 4]), step('solder', 'b', null, 0, [3, 4])],
    };
    expect(cablePath(cable)).toEqual([[[0, 0], [3, 4]]]);
    const crossing: ThreadCable = {
      length: 2,
      steps: [step('solder', 'a', null, 0, [0, 0]), step('lay', 'p', 'bottom', 1, [1, 0]), step('pogo', 'q', null, 0, [9, 9]), step('lay', 'b', 'bottom', 1, [9, 8]), step('solder', 'b', null, 0, [9, 8])],
    };
    expect(cablePath(crossing)).toEqual([[[0, 0], [1, 0]], [[9, 9], [9, 8]]]);
    expect(cablePath({ length: 0, steps: [] })).toEqual([]);
  });
});
