import './style.css';
import { loadInitial, solve } from './api';
import { DEFAULT_LAYERS, renderFlat, type Layers } from './flatView';
import { FoldedView } from './foldedView';
import { renderBadge, renderLayerToggles, renderLegend, renderSummary } from './info';
import { emptySeams, jointName, ParamsPanel, paramsFromResult } from './paramsPanel';
import * as THREE from 'three';
import { NET_COLOR } from './colors';
import { cableSizes } from './geometry';
import { ThreadAnimator } from './threadAnim';
import { loadPartModels } from './partModels';
import { markNow, renderThreading, type Selection } from './threading';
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
let picked: Selection = { net: 'PWR', cable: 0 };

const threadView = new FoldedView(byId('thread-canvas'), () => undefined);
const threadMat = new THREE.MeshStandardMaterial({ color: NET_COLOR.PWR, roughness: 0.5 });
let animator: ThreadAnimator | null = null;
let animNet = '';
let run = 0;
let playing = true;
let lastTime = 0;
const scrub = byId<HTMLInputElement>('thread-scrub');
const playButton = byId('thread-play');

function drawThreading(): void {
  if (current === null) return;
  renderThreading(byId('thread-steps'), byId('thread-flat'), current, picked, (s) => {
    const netChanged = s.net !== picked.net;
    picked = s;
    if (netChanged) setupAnimation();
    if (animator !== null) run = animator.startOf(s.cable);
    drawThreading();
  });
}

// Threads the picked net's cables one by one on the folded model.
function setupAnimation(): void {
  const r = current;
  if (r === null) return;
  if (animator === null) {
    animator = new ThreadAnimator(cableSizes(r.params).wireRadius, threadMat);
    threadView.addOverlay(animator.group);
  }
  threadMat.color.set(NET_COLOR[picked.net]);
  animator.setCables(r.threading.find((t) => t.net === picked.net)?.cables ?? [], r.faces, threadView.cableLevels());
  animNet = picked.net;
  run = 0;
  scrub.max = String(animator.total);
}

function animate(time: number): void {
  const dt = lastTime === 0 ? 0 : (time - lastTime) / 1000;
  lastTime = time;
  if (animator !== null && !byId('thread-view').hidden) {
    if (playing) run = Math.min(animator.total, run + Number(byId<HTMLSelectElement>('thread-speed').value) * dt);
    scrub.value = String(run);
    const now = animator.show(run);
    if (now.cable >= 0 && now.cable !== picked.cable) {
      picked = { net: picked.net, cable: now.cable };
      drawThreading();
      byId('thread-steps').querySelector('.cable.on')?.scrollIntoView({ block: 'nearest' });
    }
    markNow(byId('thread-steps'), animNet, now.cable, now.step);
  }
  requestAnimationFrame(animate);
}

playButton.addEventListener('click', () => {
  playing = !playing;
  playButton.textContent = playing ? 'pause' : 'play';
});
byId('thread-restart').addEventListener('click', () => {
  run = 0;
  playing = true;
  playButton.textContent = 'pause';
});
scrub.addEventListener('input', () => (run = Number(scrub.value)));
requestAnimationFrame(animate);

for (const tab of document.querySelectorAll<HTMLButtonElement>('#tabs button')) {
  tab.addEventListener('click', () => {
    for (const other of document.querySelectorAll('#tabs button')) other.classList.toggle('on', other === tab);
    byId('sim-view').hidden = tab.dataset['tab'] !== 'sim';
    byId('thread-view').hidden = tab.dataset['tab'] !== 'threading';
  });
}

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
  threadView.setResult(r);
  threadView.setFoldNow(1);
  threadView.setWiresVisible(false);
  setupAnimation();
  drawThreading();
  folded.setResult(r);
  renderBadge(byId('badge'), r.verification);
  renderSummary(byId('summary'), r);
  const empty = emptySeams(r.pogoConnectors, 6);
  byId('pins-note').textContent = empty.length === 0 ? '' : `no room for a housing on ${empty.map(jointName).join(', ')}`;
}

let latest = 0;
async function resolve(params: RouteParams): Promise<void> {
  const ticket = ++latest;
  status.textContent = 'solving…';
  status.className = '';
  try {
    const r = await solve(params);
    await loadPartModels(r.components.map((c) => c.footprint));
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
new ParamsPanel(byId('pins'), paramsFromResult(initial.params), (p) => void resolve(p));
await loadPartModels(initial.components.map((c) => c.footprint));
show(initial);
