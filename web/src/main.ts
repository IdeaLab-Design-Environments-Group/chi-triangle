import './style.css';
import { loadInitial, solve } from './api';
import { DEFAULT_LAYERS, renderFlat, type Layers } from './flatView';
import { FoldedView } from './foldedView';
import { renderBadge, renderLayerToggles, renderLegend, renderSummary } from './info';
import { emptySeams, ParamsPanel, paramsFromResult } from './paramsPanel';
import type { RouteParams, RouteResult } from './types';

function byId<T extends HTMLElement = HTMLElement>(id: string): T {
  const node = document.getElementById(id);
  if (node === null) throw new Error(`missing #${id}`);
  return node as T;
}

const status = byId('status');
const flatRoot = byId('flat');
const foldSlider = byId<HTMLInputElement>('fold');
const foldValue = byId('fold-val');

let current: RouteResult | null = null;
let layers: Layers = DEFAULT_LAYERS;
let dragging = false;

const folded = new FoldedView(byId('canvas'), (t) => {
  foldValue.textContent = `${Math.round(t * 100)}%`;
  if (!dragging) foldSlider.value = String(t);
});

function drawFlat(): void {
  if (current === null) return;
  const title = flatRoot.querySelector('.pane-title');
  renderFlat(flatRoot, current, layers);
  if (title) flatRoot.prepend(title);
}

function showLayers(): void {
  renderLayerToggles(byId('layers'), layers, (next) => {
    layers = next;
    showLayers();
    drawFlat();
  });
}

function show(r: RouteResult): void {
  current = r;
  drawFlat();
  folded.setResult(r);
  renderBadge(byId('badge'), r.verification);
  renderSummary(byId('summary'), r);
  const empty = emptySeams(r.pogoConnectors, 3);
  byId('pins-note').textContent = empty.length === 0 ? '' : `no room for a housing on seam ${empty.map((s) => s + 1).join(', ')}`;
}

let latest = 0;
async function resolve(params: RouteParams): Promise<void> {
  const ticket = ++latest;
  status.textContent = 'solving…';
  status.className = '';
  try {
    const r = await solve(params);
    if (ticket !== latest) return;
    show(r);
    status.textContent = '';
  } catch (e) {
    if (ticket !== latest) return;
    status.textContent = e instanceof Error ? e.message : String(e);
    status.className = 'error';
  }
}

foldSlider.addEventListener('pointerdown', () => (dragging = true));
foldSlider.addEventListener('pointerup', () => (dragging = false));
foldSlider.addEventListener('input', () => folded.setTarget(Number(foldSlider.value)));
byId('refold').addEventListener('click', () => folded.replay());

renderLegend(byId('legend'));
showLayers();
const initial = await loadInitial();
new ParamsPanel(byId('params'), byId('pins'), paramsFromResult(initial.params), (p) => void resolve(p));
show(initial);
