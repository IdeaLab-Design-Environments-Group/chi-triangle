import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { debounce, emptySeams, paramsFromResult } from '../src/paramsPanel';

describe('debounce', () => {
  beforeEach(() => vi.useFakeTimers());
  afterEach(() => vi.useRealTimers());

  it('fires once with the last arguments', () => {
    const fn = vi.fn();
    const d = debounce(fn, 100);
    d(1);
    d(2);
    vi.advanceTimersByTime(99);
    expect(fn).not.toHaveBeenCalled();
    vi.advanceTimersByTime(1);
    expect(fn).toHaveBeenCalledTimes(1);
    expect(fn).toHaveBeenCalledWith(2);
  });
});

describe('paramsFromResult', () => {
  it('picks the six tunable keys and fills defaults', () => {
    expect(paramsFromResult({ L: 80, wirePitch: 3 })).toMatchObject({ L: 80, wirePitch: 3, wHinge: 5, wConnector: 10 });
    expect(paramsFromResult({ wConnector: 12 }).wConnector).toBe(12);
  });
});

describe('paramsFromResult pin counts', () => {
  it('keeps per-seam pin counts and defaults to 2', () => {
    expect(paramsFromResult({ pogoPins: [2, 4, 5] }).pogoPins).toEqual([2, 4, 5]);
    expect(paramsFromResult({}).pogoPins).toEqual([2, 2, 2]);
  });
});

describe('emptySeams', () => {
  it('lists seams with no connector, 0-based', () => {
    const c = (seam: number) => ({ seam }) as never;
    expect(emptySeams([c(0), c(2), c(0)], 3)).toEqual([1]);
    expect(emptySeams([], 3)).toEqual([0, 1, 2]);
  });
});
