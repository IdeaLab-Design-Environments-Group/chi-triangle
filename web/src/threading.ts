import { NET_COLOR } from './colors';
import { renderFlat, DEFAULT_LAYERS } from './flatView';
import { el } from './svg';
import type { NetName, RouteResult, ThreadCable, ThreadStep, Vec2 } from './types';

export function stepText(s: ThreadStep): string {
  switch (s.action) {
    case 'solder': return `solder to ${s.label}`;
    case 'lay': return `lay ${s.side === 'bottom' ? 'underneath' : 'on top'} to ${s.label}, ${s.length.toFixed(1)} mm`;
    case 'pass': return `pull through to ${s.label}`;
    case 'pogo': return `cross on ${s.label}`;
    case 'end': return `tie off at ${s.label}`;
  }
}

// The cable's points on each face; a pogo crossing jumps to another face, so it starts a new piece.
export function cablePath(c: ThreadCable): Vec2[][] {
  const pieces: Vec2[][] = [];
  let piece: Vec2[] = [];
  for (const s of c.steps) {
    if (s.action === 'pogo' && piece.length > 0) {
      pieces.push(piece);
      piece = [];
    }
    const last = piece[piece.length - 1];
    if (last === undefined || last[0] !== s.at.pos[0] || last[1] !== s.at.pos[1]) piece = [...piece, s.at.pos];
  }
  if (piece.length > 0) pieces.push(piece);
  return pieces;
}

export interface Selection {
  net: NetName;
  cable: number;
}

function drawHighlight(root: HTMLElement, net: NetName, cable: ThreadCable): void {
  const g = root.querySelector('svg > g');
  if (g === null) return;
  el('rect', { x: -1e3, y: -1e3, width: 2e3, height: 2e3, fill: '#fff', 'fill-opacity': 0.6 }, g);
  for (const piece of cablePath(cable))
    el('polyline', {
      points: piece.map(([x, y]) => `${x},${y}`).join(' '),
      fill: 'none', stroke: NET_COLOR[net], 'stroke-width': 1.6, 'stroke-linecap': 'round', 'stroke-linejoin': 'round',
    }, g);
  const ends = [cable.steps[0], cable.steps[cable.steps.length - 1]];
  ends.forEach((s, i) => {
    if (s === undefined) return;
    el('circle', { cx: s.at.pos[0], cy: s.at.pos[1], r: 1.6, fill: i === 0 ? '#1f6feb' : '#fff', stroke: '#1f6feb', 'stroke-width': 0.5 }, g);
  });
}

// Per net, its cables in threading order; picking a step list shows that cable on the flat net.
export function renderThreading(list: HTMLElement, flat: HTMLElement, r: RouteResult, sel: Selection, onSelect: (s: Selection) => void): void {
  list.replaceChildren();
  for (const t of r.threading) {
    const head = document.createElement('h3');
    head.textContent = `${t.net}: ${t.cables.length} cables, ${t.cables.reduce((a, c) => a + c.length, 0).toFixed(0)} mm`;
    head.style.color = NET_COLOR[t.net];
    list.appendChild(head);
    t.cables.forEach((c, i) => {
      const card = document.createElement('div');
      card.className = 'cable' + (sel.net === t.net && sel.cable === i ? ' on' : '');
      card.dataset['net'] = t.net;
      card.dataset['cable'] = String(i);
      const title = document.createElement('div');
      title.className = 'cable-title';
      title.textContent = `cable ${i + 1} · ${c.length.toFixed(1)} mm`;
      const ol = document.createElement('ol');
      for (const s of c.steps) {
        const li = document.createElement('li');
        li.textContent = stepText(s);
        ol.appendChild(li);
      }
      card.append(title, ol);
      card.addEventListener('click', () => onSelect({ net: t.net, cable: i }));
      list.appendChild(card);
    });
  }
  const title = flat.querySelector('.pane-title');
  renderFlat(flat, r, DEFAULT_LAYERS);
  if (title) flat.prepend(title);
  const cable = r.threading.find((t) => t.net === sel.net)?.cables[sel.cable];
  if (cable !== undefined) drawHighlight(flat, sel.net, cable);
}

// Marks the step being threaded now and keeps its cable in view.
export function markNow(list: HTMLElement, net: string, cable: number, step: number): void {
  for (const old of list.querySelectorAll('.now')) old.classList.remove('now');
  const card = list.querySelector<HTMLElement>(`.cable[data-net="${net}"][data-cable="${cable}"]`);
  if (card === null) return;
  card.classList.add('now');
  card.querySelectorAll('li')[step]?.classList.add('now');
}
