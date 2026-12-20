import { COPPER, GOLD, HINGE, HOUSING, MAGNET, MASK, NET_COLOR, SEAM } from './colors';
import type { Layers } from './flatView';
import type { Hole, RouteResult, Segment, Verification } from './types';

export function drilledHoles(holes: readonly Hole[]): number {
  return holes.filter((h) => h.through).length;
}

export function countSegments(nets: readonly { segments: readonly Segment[] }[], kind: Segment['kind']): number {
  return nets.reduce((n, net) => n + net.segments.filter((s) => s.kind === kind).length, 0);
}

export function renderBadge(root: HTMLElement, v: Verification): void {
  root.replaceChildren();
  const head = document.createElement('div');
  head.className = `badge ${v.ok ? 'ok' : 'bad'}`;
  head.textContent = v.ok ? 'verified' : v.shorts.length > 0 ? `${v.shorts.length} short(s)` : 'open circuit';
  root.appendChild(head);
  for (const n of v.nets) {
    const row = document.createElement('div');
    row.className = 'net-row';
    row.innerHTML = `<i style="background:${NET_COLOR[n.name]}"></i>${n.name}<span>${n.reached}/${n.terminals}</span>`;
    root.appendChild(row);
  }
  for (const m of [...v.shorts, ...v.messages]) {
    const row = document.createElement('div');
    row.className = 'msg';
    row.textContent = m;
    root.appendChild(row);
  }
}

export function renderSummary(root: HTMLElement, r: RouteResult): void {
  const used = (xs: readonly { net: unknown }[]): number => xs.filter((x) => x.net !== null).length;
  const rows: [string, string][] = [
    ['wire length', `${r.nets.reduce((n, net) => n + net.length, 0).toFixed(0)} mm`],
    ['holes drilled', `${drilledHoles(r.holes)} / ${r.holes.length}`],
    ['hinge crossings', String(countSegments(r.nets, 'hinge'))],
    ['cuts across inside', String(countSegments(r.nets, 'inside'))],
    ['connectors used', `${r.pogoConnectors.filter((c) => c.used).length} / ${r.pogoConnectors.length}`],
    ['pogo pins used', `${used(r.pogoPairs)} / ${r.pogoPairs.length}`],
  ];
  root.innerHTML = rows.map(([k, v]) => `<div><span>${k}</span><b>${v}</b></div>`).join('');
}

const LEGEND: readonly { label: string; swatch: string }[] = [
  { label: 'PWR wire', swatch: `<i class="bar" style="background:${NET_COLOR.PWR}"></i>` },
  { label: 'GND wire', swatch: `<i class="bar" style="background:${NET_COLOR.GND}"></i>` },
  { label: 'underside (dashed)', swatch: `<i class="bar dashed" style="border-color:${NET_COLOR.GND}"></i>` },
  { label: 'hole (cable goes through)', swatch: '<i class="dot" style="background:#30343a"></i>' },
  { label: 'cut across inside, joined after folding (dotted)', swatch: `<i class="bar dashed" style="border-color:${NET_COLOR.PWR}"></i>` },
  { label: 'hinge', swatch: `<i class="bar" style="background:${HINGE}"></i>` },
  { label: 'seam', swatch: `<i class="bar dashed" style="border-color:${SEAM}"></i>` },
  { label: 'LED / pad', swatch: `<i class="chip" style="background:${COPPER}"></i><i class="dot" style="background:${MASK}"></i>` },
  { label: 'pogo connector', swatch: `<i class="housing" style="background:${HOUSING}"><i class="dot" style="background:${MAGNET}"></i><i class="pin" style="background:${GOLD}"></i><i class="dot" style="background:${MAGNET}"></i></i>` },
];

export function renderLegend(root: HTMLElement): void {
  root.innerHTML = LEGEND.map((i) => `<div class="legend-row"><span class="sw">${i.swatch}</span>${i.label}</div>`).join('');
}

const LAYER_LABELS: Record<keyof Layers, string> = {
  field: 'cross field',
  lanes: 'lanes',
  freeHoles: 'free holes',
  slots: 'hinge slots',
  pogoCandidates: 'unused connectors',
};

export function renderLayerToggles(root: HTMLElement, layers: Layers, onChange: (next: Layers) => void): void {
  root.replaceChildren();
  for (const key of Object.keys(LAYER_LABELS) as (keyof Layers)[]) {
    const label = document.createElement('label');
    const box = document.createElement('input');
    box.type = 'checkbox';
    box.checked = layers[key];
    box.addEventListener('change', () => onChange({ ...layers, [key]: box.checked }));
    label.append(box, LAYER_LABELS[key]);
    root.appendChild(label);
  }
}
