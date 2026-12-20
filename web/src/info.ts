import { NET_COLOR } from './colors';
import type { Verification } from './types';

export function renderBadge(root: HTMLElement, v: Verification): void {
  root.replaceChildren();
  const head = document.createElement('div');
  const hasShorts = v.shorts.length > 0;
  head.className = `badge ${v.ok ? 'ok' : 'bad'}`;
  head.textContent = v.ok ? 'verified ok' : hasShorts ? `shorts: ${v.shorts.length}` : 'not connected';
  root.appendChild(head);
  for (const n of v.nets) {
    const row = document.createElement('div');
    row.className = 'net-row';
    row.style.color = NET_COLOR[n.name];
    row.textContent = `${n.name}: ${n.reached}/${n.terminals} terminals${n.connected ? '' : ' (open)'}`;
    root.appendChild(row);
  }
  for (const m of [...v.shorts, ...v.messages]) {
    const row = document.createElement('div');
    row.className = 'msg';
    row.textContent = m;
    root.appendChild(row);
  }
}

const LEGEND: readonly { label: string; swatch: string }[] = [
  { label: 'PWR wire (solid: top, dashed: bottom)', swatch: `<svg width="34" height="10"><line x1="0" y1="5" x2="34" y2="5" stroke="${NET_COLOR.PWR}" stroke-width="2"/></svg>` },
  { label: 'GND wire', swatch: `<svg width="34" height="10"><line x1="0" y1="5" x2="34" y2="5" stroke="${NET_COLOR.GND}" stroke-width="2" stroke-dasharray="6 3"/></svg>` },
  { label: 'hinge edge', swatch: '<svg width="34" height="10"><line x1="0" y1="5" x2="34" y2="5" stroke="#2a8a4a" stroke-width="3"/></svg>' },
  { label: 'seam edge', swatch: '<svg width="34" height="10"><line x1="0" y1="5" x2="34" y2="5" stroke="#333" stroke-width="1.5" stroke-dasharray="5 3"/></svg>' },
  { label: 'used hole', swatch: `<svg width="34" height="10"><circle cx="17" cy="5" r="4" fill="${NET_COLOR.PWR}"/></svg>` },
  { label: 'free hole', swatch: '<svg width="34" height="10"><circle cx="17" cy="5" r="3" fill="none" stroke="#999"/></svg>' },
  { label: 'hinge slot', swatch: '<svg width="34" height="10"><rect x="13" y="1" width="8" height="8" fill="none" stroke="#2a8a4a" transform="rotate(45 17 5)"/></svg>' },
  { label: 'pogo pin / pad', swatch: `<svg width="34" height="10"><circle cx="5" cy="5" r="4" fill="${NET_COLOR.GND}"/><line x1="9" y1="5" x2="25" y2="5" stroke="${NET_COLOR.GND}" stroke-dasharray="2 2"/><rect x="25" y="1" width="8" height="8" fill="none" stroke="${NET_COLOR.GND}"/></svg>` },
  { label: 'field cross', swatch: '<svg width="34" height="10"><line x1="12" y1="5" x2="22" y2="5" stroke="#b9a77a"/><line x1="17" y1="0" x2="17" y2="10" stroke="#b9a77a"/></svg>' },
  { label: 'lane', swatch: '<svg width="34" height="10"><line x1="0" y1="5" x2="34" y2="5" stroke="#7aa7a0"/></svg>' },
];

export function renderLegend(root: HTMLElement): void {
  root.replaceChildren();
  for (const item of LEGEND) {
    const row = document.createElement('div');
    row.className = 'legend-row';
    row.innerHTML = item.swatch;
    const text = document.createElement('span');
    text.textContent = item.label;
    row.appendChild(text);
    root.appendChild(row);
  }
}
