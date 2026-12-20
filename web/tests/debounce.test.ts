import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { debounce, paramsFromResult } from '../src/paramsPanel';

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
    expect(paramsFromResult({ L: 80, wirePitch: 3 })).toMatchObject({ L: 80, wirePitch: 3, wHinge: 5 });
  });
});
