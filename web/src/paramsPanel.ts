import type { PogoConnector, RouteParams, SeamPins } from './types';

type NumberKey = Exclude<keyof RouteParams, 'pogoPins' | 'L'>;

interface Spec {
  key: NumberKey;
  min: number;
  max: number;
  step: number;
}

// Below 50 mm the CR2032 holder no longer fits on the centre face.
export const L_CHOICES = [50, 60, 80, 100, 120] as const;

const SPECS: readonly Spec[] = [
  { key: 'wField', min: 0, max: 10, step: 0.1 },
  { key: 'wHinge', min: 0, max: 60, step: 1 },
  { key: 'wPogo', min: 0, max: 60, step: 1 },
  { key: 'wConnector', min: 0, max: 60, step: 1 },
  { key: 'wInside', min: 0, max: 60, step: 1 },
];

const PIN_CHOICES = [2, 3, 4, 5] as const;
const DEBOUNCE_MS = 300;

export function debounce<A extends unknown[]>(fn: (...a: A) => void, ms: number): (...a: A) => void {
  let timer: ReturnType<typeof setTimeout> | undefined;
  return (...a) => {
    clearTimeout(timer);
    timer = setTimeout(() => fn(...a), ms);
  };
}

function num(v: number | readonly number[] | undefined, fallback: number): number {
  return typeof v === 'number' ? v : fallback;
}

function seamPins(v: number | readonly number[] | undefined): SeamPins {
  return Array.isArray(v) && v.length === 3 ? [v[0]!, v[1]!, v[2]!] : [2, 2, 2];
}

export function paramsFromResult(p: Record<string, number | readonly number[]>): RouteParams {
  return {
    L: num(p.L, 60),
    wField: num(p.wField, 0.5),
    wHinge: num(p.wHinge, 30),
    wPogo: num(p.wPogo, 20),
    wConnector: num(p.wConnector, 10),
    wInside: num(p.wInside, 20),
    pogoPins: seamPins(p.pogoPins),
  };
}

export function emptySeams(connectors: readonly Pick<PogoConnector, 'seam'>[], seams: number): number[] {
  const used = new Set(connectors.map((c) => c.seam));
  return Array.from({ length: seams }, (_, s) => s).filter((s) => !used.has(s));
}

export class ParamsPanel {
  private readonly inputs = new Map<NumberKey, HTMLInputElement>();
  private readonly lengthSelect = document.createElement('select');
  private readonly pinSelects: HTMLSelectElement[] = [];
  private readonly notify: () => void;

  constructor(root: HTMLElement, pinsRoot: HTMLElement, initial: RouteParams, onChange: (p: RouteParams) => void) {
    this.notify = debounce(() => onChange(this.values()), DEBOUNCE_MS);
    const lengthLabel = document.createElement('label');
    const lengthName = document.createElement('span');
    lengthName.textContent = 'L (mm)';
    for (const n of L_CHOICES) this.lengthSelect.add(new Option(String(n), String(n), false, n === initial.L));
    this.lengthSelect.addEventListener('change', () => onChange(this.values()));
    lengthLabel.append(lengthName, this.lengthSelect);
    root.appendChild(lengthLabel);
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
    }
    initial.pogoPins.forEach((pins, seam) => {
      const label = document.createElement('label');
      const name = document.createElement('span');
      name.textContent = `seam ${seam + 1}`;
      const select = document.createElement('select');
      for (const n of PIN_CHOICES) select.add(new Option(`${n}-pin`, String(n), false, n === pins));
      select.addEventListener('change', () => onChange(this.values()));
      label.append(name, select);
      pinsRoot.appendChild(label);
      this.pinSelects.push(select);
    });
  }

  values(): RouteParams {
    const get = (k: NumberKey): number => Number(this.inputs.get(k)?.value);
    const pins = this.pinSelects.map((s) => Number(s.value));
    return {
      L: Number(this.lengthSelect.value),
      wField: get('wField'),
      wHinge: get('wHinge'),
      wPogo: get('wPogo'),
      wConnector: get('wConnector'),
      wInside: get('wInside'),
      pogoPins: [pins[0] ?? 2, pins[1] ?? 2, pins[2] ?? 2],
    };
  }
}
