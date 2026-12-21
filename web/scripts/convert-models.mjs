// Converts the fab library STEP models used by the parts into mesh JSON the viewer loads.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import occtimportjs from 'occt-import-js';

const here = path.dirname(fileURLToPath(import.meta.url));
const lib = path.resolve(here, '../../footprints/fab');
const out = path.resolve(here, '../public/models');
const footprints = ['LED_1206', 'Battery-Holder_Coin-Cell_CR2032_Linx_BAT-HLD-001'];

function xyz(block, key) {
  const m = new RegExp(`\\(${key}\\s*\\(xyz\\s+([-\\d.e]+)\\s+([-\\d.e]+)\\s+([-\\d.e]+)\\)`).exec(block);
  return m ? [Number(m[1]), Number(m[2]), Number(m[3])] : undefined;
}

const round = (a) => Array.from(a, (v) => Math.round(v * 1e4) / 1e4);

const occt = await occtimportjs();
fs.mkdirSync(out, { recursive: true });
for (const name of footprints) {
  const text = fs.readFileSync(path.join(lib, `${name}.kicad_mod`), 'utf8');
  const start = text.indexOf('(model ');
  const block = text.slice(start);
  const step = path.basename(/\(model\s+"([^"]+)"/.exec(block)[1]);
  const result = occt.ReadStepFile(fs.readFileSync(path.join(lib, '3dshapes', step)), null);
  if (!result.success) throw new Error(`cannot read ${step}`);
  const meshes = result.meshes.map((m) => ({
    color: m.color ?? null,
    position: round(m.attributes.position.array),
    normal: m.attributes.normal ? round(m.attributes.normal.array) : null,
    index: Array.from(m.index.array),
  }));
  const model = {
    source: step,
    offset: xyz(block, 'offset') ?? [0, 0, 0],
    scale: xyz(block, 'scale') ?? [1, 1, 1],
    rotate: xyz(block, 'rotate') ?? [0, 0, 0],
    meshes,
  };
  fs.writeFileSync(path.join(out, `${name}.json`), JSON.stringify(model));
  console.log(name, step, meshes.length, 'meshes');
}
