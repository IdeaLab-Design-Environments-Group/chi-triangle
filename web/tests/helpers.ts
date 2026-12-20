import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import type { RouteResult } from '../src/types';

const read = (rel: string): unknown => JSON.parse(readFileSync(fileURLToPath(new URL(rel, import.meta.url)), 'utf8'));

export const sample = read('../public/sample-result.json') as RouteResult;
export const schema = read('../../schema/result.schema.json') as object;
