import * as THREE from 'three';
import type { Vec2 } from './types';

// A fab library STEP model as converted by scripts/convert-models.mjs, with its footprint's model transform.
export interface PartModel {
  source: string;
  offset: [number, number, number];  // mm
  scale: [number, number, number];
  rotate: [number, number, number];  // degrees
  meshes: { color: [number, number, number] | null; position: number[]; normal: number[] | null; index: number[] }[];
}

const deg = Math.PI / 180;

// KiCad negates the model's rotate angles and applies scale, then x, y, z rotations, then offset.
export function modelMatrix(m: PartModel): THREE.Matrix4 {
  const [rx, ry, rz] = m.rotate;
  const rotation = new THREE.Matrix4()
    .makeRotationZ(-rz * deg)
    .multiply(new THREE.Matrix4().makeRotationY(-ry * deg))
    .multiply(new THREE.Matrix4().makeRotationX(-rx * deg));
  return new THREE.Matrix4()
    .makeTranslation(...m.offset)
    .multiply(rotation)
    .multiply(new THREE.Matrix4().makeScale(...m.scale));
}

// Footprint frame onto a face: x along the part axis, y to its left, z up off the tile at height z.
export function partMatrix(pos: Vec2, axis: Vec2, z: number): THREE.Matrix4 {
  const x = new THREE.Vector3(axis[0], axis[1], 0).normalize();
  const y = new THREE.Vector3(-x.y, x.x, 0);
  return new THREE.Matrix4().makeBasis(x, y, new THREE.Vector3(0, 0, 1)).setPosition(pos[0], pos[1], z);
}

export function modelGroup(m: PartModel): THREE.Group {
  const group = new THREE.Group();
  for (const mesh of m.meshes) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(mesh.position, 3));
    if (mesh.normal) geo.setAttribute('normal', new THREE.Float32BufferAttribute(mesh.normal, 3));
    else geo.computeVertexNormals();
    geo.setIndex(mesh.index);
    const color = mesh.color ? new THREE.Color(...mesh.color) : new THREE.Color('#b0b4ba');
    group.add(new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color, roughness: 0.5, metalness: 0.2 })));
  }
  group.applyMatrix4(modelMatrix(m));
  return group;
}

const cache = new Map<string, PartModel | null>();

// Loads each footprint's model once; a footprint without one stays null and is drawn as a block.
export async function loadPartModels(footprints: Iterable<string>, base = ''): Promise<void> {
  await Promise.all(
    [...new Set(footprints)].filter((f) => !cache.has(f)).map(async (f) => {
      try {
        const res = await fetch(`${base}models/${f}.json`);
        cache.set(f, res.ok ? ((await res.json()) as PartModel) : null);
      } catch {
        cache.set(f, null);
      }
    }),
  );
}

export function partModel(footprint: string): PartModel | null {
  return cache.get(footprint) ?? null;
}
