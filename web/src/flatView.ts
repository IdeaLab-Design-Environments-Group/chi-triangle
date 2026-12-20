import { netColor, NET_COLOR } from './colors';
import { el } from './svg';
import type { Face, RouteResult, Vec2 } from './types';

function pointsAttr(pts: readonly Vec2[]): string {
  return pts.map(([x, y]) => `${x},${y}`).join(' ');
}

function bounds(faces: readonly Face[]): { x: number; y: number; w: number; h: number } {
  const pts = faces.flatMap((f) => f.flat);
  const xs = pts.map((p) => p[0]);
  const ys = pts.map((p) => p[1]);
  const pad = 8;
  const x = Math.min(...xs) - pad;
  const y = Math.min(...ys) - pad;
  return { x, y, w: Math.max(...xs) + pad - x, h: Math.max(...ys) + pad - y };
}

function drawFaces(g: Element, faces: readonly Face[]): void {
  for (const f of faces) {
    el('polygon', { points: pointsAttr(f.flat), fill: '#f4f1e8', stroke: 'none' }, g);
    f.sides.forEach((side, k) => {
      const a = f.flat[k]!;
      const b = f.flat[(k + 1) % 3]!;
      const hinge = side.kind === 'hinge';
      el(
        'line',
        {
          x1: a[0], y1: a[1], x2: b[0], y2: b[1],
          stroke: hinge ? '#2a8a4a' : '#333',
          'stroke-width': hinge ? 1.4 : 0.8,
          'stroke-dasharray': hinge ? '' : '3 1.5',
        },
        g,
      );
    });
  }
}

function drawField(g: Element, r: RouteResult): void {
  const h = 1.6;
  for (const s of r.field) {
    for (const d of s.dirs) {
      el('line', {
        x1: s.pos[0] - d[0] * h, y1: s.pos[1] - d[1] * h,
        x2: s.pos[0] + d[0] * h, y2: s.pos[1] + d[1] * h,
        stroke: '#b9a77a', 'stroke-width': 0.35,
      }, g);
    }
  }
}

function drawLanes(g: Element, r: RouteResult): void {
  for (const l of r.lanes) {
    el('polyline', {
      points: pointsAttr(l.points), fill: 'none',
      stroke: l.family === 0 ? '#7aa7a0' : '#a07aa7', 'stroke-width': 0.3, 'stroke-opacity': 0.8,
    }, g);
  }
}

function drawHoles(g: Element, r: RouteResult): void {
  for (const h of r.holes) {
    const used = h.net !== null;
    el('circle', {
      cx: h.pos[0], cy: h.pos[1], r: used ? 0.8 : 0.5,
      fill: used ? netColor(h.net) : 'none', stroke: used ? 'none' : '#999', 'stroke-width': 0.25,
    }, g);
  }
  for (const s of r.hingeSlots) {
    const [x, y] = s.pos;
    el('rect', {
      x: x - 1, y: y - 1, width: 2, height: 2, fill: 'none',
      stroke: s.net ? netColor(s.net) : '#2a8a4a', 'stroke-width': 0.4,
      transform: `rotate(45 ${x} ${y})`,
    }, g);
  }
}

function drawPogo(g: Element, r: RouteResult): void {
  for (const p of r.pogoPairs) {
    const [px, py] = p.pin.pos;
    const [qx, qy] = p.pad.pos;
    const color = p.net ? NET_COLOR[p.net] : '#666';
    el('line', { x1: px, y1: py, x2: qx, y2: qy, stroke: color, 'stroke-width': 0.3, 'stroke-dasharray': '1 1' }, g);
    el('circle', { cx: px, cy: py, r: 1.2, fill: color }, g);
    el('rect', { x: qx - 1.2, y: qy - 1.2, width: 2.4, height: 2.4, fill: 'none', stroke: color, 'stroke-width': 0.5 }, g);
  }
}

function drawComponents(g: Element, r: RouteResult): void {
  for (const c of r.components) {
    const [x, y] = c.pos;
    if (c.kind === 'battery') {
      el('rect', { x: x - 8, y: y - 4, width: 16, height: 8, rx: 1, fill: '#e8e8e8', 'fill-opacity': 0.7, stroke: '#444', 'stroke-width': 0.4 }, g);
    } else {
      el('circle', { cx: x, cy: y, r: 2.6, fill: '#fff6c8', stroke: '#444', 'stroke-width': 0.4 }, g);
    }
    for (const p of c.pads) {
      el('rect', { x: p.pos[0] - 0.7, y: p.pos[1] - 0.7, width: 1.4, height: 1.4, fill: NET_COLOR[p.net] }, g);
    }
    const ty = y + (c.kind === 'battery' ? 5.6 : 4.2);
    const t = el('text', {
      x, y: ty, 'font-size': 2.4, 'text-anchor': 'middle', fill: '#333',
      transform: `translate(${x} ${ty}) scale(1 -1) translate(${-x} ${-ty})`,
    }, g);
    t.textContent = c.id;
  }
}

function drawWires(g: Element, r: RouteResult): void {
  for (const net of r.nets) {
    for (const s of net.segments) {
      if (s.kind === 'flip') {
        el('circle', { cx: s.a.pos[0], cy: s.a.pos[1], r: 1.1, fill: 'none', stroke: NET_COLOR[net.name], 'stroke-width': 0.35 }, g);
        continue;
      }
      if (s.kind === 'pogo') continue;
      el('line', {
        x1: s.a.pos[0], y1: s.a.pos[1], x2: s.b.pos[0], y2: s.b.pos[1],
        stroke: NET_COLOR[net.name], 'stroke-width': 0.7,
        'stroke-dasharray': s.side === 'bottom' ? '2 1.2' : '', 'stroke-linecap': 'round',
      }, g);
    }
  }
}

export function renderFlat(root: HTMLElement, r: RouteResult): void {
  root.replaceChildren();
  const b = bounds(r.faces);
  const svg = el('svg', { viewBox: `${b.x} ${b.y} ${b.w} ${b.h}`, preserveAspectRatio: 'xMidYMid meet' });
  // flat-net y grows upward, SVG downward
  const g = el('g', { transform: `translate(0 ${2 * b.y + b.h}) scale(1 -1)` }, svg);
  drawFaces(g, r.faces);
  drawField(g, r);
  drawLanes(g, r);
  drawComponents(g, r);
  drawWires(g, r);
  drawHoles(g, r);
  drawPogo(g, r);
  root.appendChild(svg);
}
