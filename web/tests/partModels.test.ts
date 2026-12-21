import { readFileSync } from 'node:fs';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { modelMatrix, partMatrix, type PartModel } from '../src/partModels';

const base: PartModel = { source: 'x.step', offset: [0, 0, 0], scale: [1, 1, 1], rotate: [0, 0, 0], meshes: [] };

function apply(m: THREE.Matrix4, p: [number, number, number]): number[] {
  return new THREE.Vector3(...p).applyMatrix4(m).toArray();
}

function close(a: number[], b: number[]): void {
  a.forEach((v, i) => expect(v).toBeCloseTo(b[i]!, 9));
}

describe('modelMatrix', () => {
  it('is the identity for a model with no transform', () => {
    close(apply(modelMatrix(base), [1, 2, 3]), [1, 2, 3]);
  });

  it('turns a model clockwise about z by rotate z degrees, as KiCad does', () => {
    close(apply(modelMatrix({ ...base, rotate: [0, 0, 90] }), [0, 1, 0]), [1, 0, 0]);
  });

  it('scales, then rotates, then offsets in mm', () => {
    const m = modelMatrix({ ...base, scale: [2, 2, 2], rotate: [0, 0, 90], offset: [1, 0, 0.5] });
    close(apply(m, [1, 0, 0]), [1, -2, 0.5]);
  });
});

describe('partMatrix', () => {
  it('lays footprint x along the part axis and y to its left, z off the tile', () => {
    const m = partMatrix([60, 15], [0, 1], 1.5);
    close(apply(m, [1, 0, 0]), [60, 16, 1.5]);
    close(apply(m, [0, 1, 0]), [59, 15, 1.5]);
    close(apply(m, [0, 0, 2]), [60, 15, 3.5]);
  });
});

describe('fab LED model', () => {
  it('lies along footprint x, across both pads, once its rotate is applied', () => {
    const model = JSON.parse(readFileSync(new URL('../public/models/LED_1206.json', import.meta.url), 'utf8')) as PartModel;
    const box = new THREE.Box3();
    const m = modelMatrix(model);
    for (const mesh of model.meshes)
      for (let i = 0; i < mesh.position.length; i += 3)
        box.expandByPoint(new THREE.Vector3(mesh.position[i], mesh.position[i + 1], mesh.position[i + 2]).applyMatrix4(m));
    expect(box.max.x - box.min.x).toBeCloseTo(3.2, 2);
    expect(box.max.y - box.min.y).toBeCloseTo(1.5, 2);
    expect(box.min.z).toBeGreaterThanOrEqual(0);
  });
});
