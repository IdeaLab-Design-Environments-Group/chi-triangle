import './style.css';
import { loadInitial, solve } from './api';
import { renderFlat } from './flatView';
import { FoldedView } from './foldedView';
import { renderBadge, renderLegend } from './info';
import { ParamsPanel, paramsFromResult } from './paramsPanel';
import type { RouteParams, RouteResult } from './types';

function byId(id: string): HTMLElement {
  const node = document.getElementById(id);
  if (node === null) throw new Error(`missing #${id}`);
  return node;
}

const status = byId('status');
const flatRoot = byId('flat');
const folded = new FoldedView(byId('canvas'));
const foldSlider = byId('fold') as HTMLInputElement;
const foldValue = byId('fold-val');

function show(r: RouteResult): void {
  renderFlat(flatRoot, r);
  folded.setResult(r);
  renderBadge(byId('badge'), r.verification);
}

let latest = 0;
async function resolve(params: RouteParams): Promise<void> {
  const ticket = ++latest;
  status.textContent = 'solving...';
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

foldSlider.addEventListener('input', () => {
  const t = Number(foldSlider.value);
  foldValue.textContent = t.toFixed(2);
  folded.setFold(t);
});

renderLegend(byId('legend'));
const initial = await loadInitial();
new ParamsPanel(byId('params'), paramsFromResult(initial.params), (p) => void resolve(p));
folded.setFold(Number(foldSlider.value));
show(initial);
