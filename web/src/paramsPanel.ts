import type { RouteParams } from './types';

interface Spec {
  key: keyof RouteParams;
  min: number;
  max: number;
  step: number;
}

const SPECS: readonly Spec[] = [
  { key: 'L', min: 30, max: 120, step: 1 },
  { key: 'wField', min: 0, max: 10, step: 0.1 },
  { key: 'wHinge', min: 0, max: 30, step: 0.5 },
  { key: 'wPogo', min: 0, max: 60, step: 1 },
  { key: 'wirePitch', min: 1, max: 6, step: 0.1 },
  { key: 'pogoPitch', min: 1, max: 6, step: 0.01 },
];

const DEBOUNCE_MS = 300;

export function debounce<A extends unknown[]>(fn: (...a: A) => void, ms: number): (...a: A) => void {
  let timer: ReturnType<typeof setTimeout> | undefined;
  return (...a) => {
    clearTimeout(timer);
    timer = setTimeout(() => fn(...a), ms);
  };
}

export function paramsFromResult(p: Record<string, number>): RouteParams {
  return {
    L: p.L ?? 60,
    wField: p.wField ?? 2,
    wHinge: p.wHinge ?? 5,
    wPogo: p.wPogo ?? 20,
    wirePitch: p.wirePitch ?? 2.5,
    pogoPitch: p.pogoPitch ?? 2.54,
  };
}

export class ParamsPanel {
  private readonly inputs = new Map<keyof RouteParams, HTMLInputElement>();
  private readonly outputs = new Map<keyof RouteParams, HTMLElement>();
  private readonly notify: () => void;

  constructor(root: HTMLElement, initial: RouteParams, onChange: (p: RouteParams) => void) {
    this.notify = debounce(() => onChange(this.values()), DEBOUNCE_MS);
    for (const spec of SPECS) {
      const label = document.createElement('label');
      const name = document.createElement('span');
      name.textContent = spec.key;
      const input = document.createElement('input');
      input.type = 'range';
      input.min = String(spec.min);
      input.max = String(spec.max);
      input.step = String(spec.step);
      input.value = String(initial[spec.key]);
      const out = document.createElement('output');
      out.textContent = input.value;
      input.addEventListener('input', () => {
        out.textContent = input.value;
        this.notify();
      });
      label.append(name, input, out);
      root.appendChild(label);
      this.inputs.set(spec.key, input);
      this.outputs.set(spec.key, out);
    }
  }

  values(): RouteParams {
    const get = (k: keyof RouteParams): number => Number(this.inputs.get(k)?.value);
    return {
      L: get('L'),
      wField: get('wField'),
      wHinge: get('wHinge'),
      wPogo: get('wPogo'),
      wirePitch: get('wirePitch'),
      pogoPitch: get('pogoPitch'),
    };
  }
}
