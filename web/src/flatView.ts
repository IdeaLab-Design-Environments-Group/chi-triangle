import { BATTERY, CLOTH, COPPER, GOLD, HINGE, HOUSING, HOUSING_FEMALE, IDLE_COLOR, MAGNET, MASK, NET_COLOR, SEAM, TILE } from './colors';
import { insetTriangle, magnetOffset, stadium } from './geometry';
import { el } from './svg';
import type { Face, Housing, PogoConnector, RouteResult, Vec2 } from './types';

export interface Layers {
  field: boolean;
  lanes: boolean;
  freeHoles: boolean;
  slots: boolean;
  pogoCandidates: boolean;
}

export const DEFAULT_LAYERS: Layers = { field: false, lanes: false, freeHoles: false, slots: false, pogoCandidates: false };

const TILE_GAP = 0.8;
const WIRE_WIDTH = 0.6;

function pointsAttr(pts: readonly Vec2[]): string {
  return pts.map(([x, y]) => `${x},${y}`).join(' ');
}

function bounds(faces: readonly Face[]): { x: number; y: number; w: number; h: number } {
  const pts = faces.flatMap((f) => f.flat);
  const xs = pts.map((p) => p[0]);
  const ys = pts.map((p) => p[1]);
  const pad = 6;
  const x = Math.min(...xs) - pad;
  const y = Math.min(...ys) - pad;
  return { x, y, w: Math.max(...xs) + pad - x, h: Math.max(...ys) + pad - y };
}

function drawFaces(g: Element, faces: readonly Face[]): void {
  for (const f of faces) {
    el('polygon', { points: pointsAttr(f.flat), fill: CLOTH }, g);
    el('polygon', { points: pointsAttr(insetTriangle([f.flat[0], f.flat[1], f.flat[2]], TILE_GAP)), fill: TILE }, g);
  }
  for (const f of faces) {
    f.sides.forEach((side, k) => {
      const a = f.flat[k]!;
      const b = f.flat[(k + 1) % 3]!;
      const hinge = side.kind === 'hinge';
      el('line', {
        x1: a[0], y1: a[1], x2: b[0], y2: b[1],
        stroke: hinge ? HINGE : SEAM, 'stroke-width': hinge ? 0.7 : 0.4,
        'stroke-dasharray': hinge ? '' : '2 1.2',
      }, g);
    });
  }
}

function drawField(g: Element, r: RouteResult): void {
  const h = 1.4;
  for (const s of r.field) {
    for (const d of s.dirs) {
      el('line', {
        x1: s.pos[0] - d[0] * h, y1: s.pos[1] - d[1] * h, x2: s.pos[0] + d[0] * h, y2: s.pos[1] + d[1] * h,
        stroke: '#7f8a99', 'stroke-width': 0.25,
      }, g);
    }
  }
}

function drawLanes(g: Element, r: RouteResult): void {
  for (const l of r.lanes) {
    el('polyline', { points: pointsAttr(l.points), fill: 'none', stroke: '#9fb3c8', 'stroke-width': 0.2 }, g);
  }
}

function drawHoles(g: Element, r: RouteResult, layers: Layers): void {
  for (const h of r.holes) {
    if (h.net === null && !layers.freeHoles) continue;
    el('circle', {
      cx: h.pos[0], cy: h.pos[1], r: 0.5,
      fill: h.net === null ? 'none' : '#30343a', stroke: h.net === null ? IDLE_COLOR : 'none', 'stroke-width': 0.15,
    }, g);
  }
  if (!layers.slots) return;
  for (const s of r.hingeSlots) {
    el('circle', { cx: s.pos[0], cy: s.pos[1], r: 0.6, fill: s.net ? NET_COLOR[s.net] : 'none', stroke: HINGE, 'stroke-width': 0.2 }, g);
  }
}

function drawHousing(g: Element, c: PogoConnector, h: Housing, fill: string, pitch: number): void {
  el('polygon', { points: pointsAttr(stadium(h.pos, h.dir, c.length, c.width)), fill }, g);
  const m = magnetOffset(c.length, c.pins, pitch);
  for (const end of [-1, 1]) {
    el('circle', { cx: h.pos[0] + h.dir[0] * m * end, cy: h.pos[1] + h.dir[1] * m * end, r: c.magnetDiameter / 2, fill: MAGNET }, g);
  }
}

function drawConnectors(g: Element, r: RouteResult, layers: Layers): void {
  const pitch = typeof r.params.pogoPitch === 'number' ? r.params.pogoPitch : 2.54;
  for (const c of r.pogoConnectors) {
    if (!c.used && !layers.pogoCandidates) continue;
    const group = el('g', { opacity: c.used ? 1 : 0.35 }, g);
    drawHousing(group, c, c.male, HOUSING, pitch);
    drawHousing(group, c, c.female, HOUSING_FEMALE, pitch);
    c.pairs.forEach((id, k) => {
      const p = r.pogoPairs[id]!;
      const net = c.pinNets[k] ?? null;
      const ring = net === null ? 'none' : NET_COLOR[net];
      el('circle', { cx: p.pin.pos[0], cy: p.pin.pos[1], r: 0.55, fill: GOLD, stroke: ring, 'stroke-width': 0.3 }, group);
      el('rect', { x: p.pad.pos[0] - 0.6, y: p.pad.pos[1] - 0.6, width: 1.2, height: 1.2, rx: 0.2, fill: GOLD, stroke: ring, 'stroke-width': 0.3 }, group);
      if (net !== null) {
        el('line', {
          x1: p.pin.pos[0], y1: p.pin.pos[1], x2: p.pad.pos[0], y2: p.pad.pos[1],
          stroke: NET_COLOR[net], 'stroke-width': 0.2, 'stroke-dasharray': '0.8 0.8', 'stroke-opacity': 0.5,
        }, g);
      }
    });
  }
}

function drawParts(g: Element, r: RouteResult): void {
  for (const c of r.components) {
    const [x, y] = c.pos;
    if (c.kind === 'battery') {
      el('circle', { cx: x, cy: y, r: 6, fill: BATTERY, stroke: '#8a8f98', 'stroke-width': 0.3 }, g);
    } else {
      const [p, q] = c.pads;
      const deg = p && q ? (Math.atan2(p.pos[1] - q.pos[1], p.pos[0] - q.pos[0]) * 180) / Math.PI : 0;
      el('rect', { x: x - 1.6, y: y - 0.9, width: 3.2, height: 1.8, rx: 0.3, fill: COPPER, transform: `rotate(${deg} ${x} ${y})` }, g);
    }
    for (const pad of c.pads) {
      el('rect', { x: pad.pos[0] - 0.6, y: pad.pos[1] - 0.6, width: 1.2, height: 1.2, fill: MASK }, g);
    }
  }
}

function drawWires(g: Element, r: RouteResult): void {
  for (const net of r.nets) {
    for (const s of net.segments) {
      if (s.kind !== 'run' && s.kind !== 'pad') continue;
      el('line', {
        x1: s.a.pos[0], y1: s.a.pos[1], x2: s.b.pos[0], y2: s.b.pos[1],
        stroke: NET_COLOR[net.name], 'stroke-width': WIRE_WIDTH, 'stroke-linecap': 'round',
        'stroke-dasharray': s.side === 'bottom' ? '1.5 1' : '',
      }, g);
    }
  }
}

export function renderFlat(root: HTMLElement, r: RouteResult, layers: Layers): void {
  root.replaceChildren();
  const b = bounds(r.faces);
  const svg = el('svg', { viewBox: `${b.x} ${b.y} ${b.w} ${b.h}`, preserveAspectRatio: 'xMidYMid meet' });
  // flat-net y grows upward, SVG downward
  const g = el('g', { transform: `translate(0 ${2 * b.y + b.h}) scale(1 -1)` }, svg);
  drawFaces(g, r.faces);
  if (layers.field) drawField(g, r);
  if (layers.lanes) drawLanes(g, r);
  drawWires(g, r);
  drawHoles(g, r, layers);
  drawConnectors(g, r, layers);
  drawParts(g, r);
  root.appendChild(svg);
}
