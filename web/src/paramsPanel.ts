import type { PogoConnector, RouteParams, SeamPins } from './types';

const PIN_CHOICES = [2, 3, 4, 5] as const;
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

// Costs are fixed at the loaded result's values; only the connector size per seam is chosen here.
export class ParamsPanel {
  private readonly pinSelects: HTMLSelectElement[] = [];

  constructor(pinsRoot: HTMLElement, private readonly initial: RouteParams, onChange: (p: RouteParams) => void) {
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
    const pins = this.pinSelects.map((s) => Number(s.value));
    return { ...this.initial, pogoPins: [pins[0] ?? 2, pins[1] ?? 2, pins[2] ?? 2] };
  }
}
