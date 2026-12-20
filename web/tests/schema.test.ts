import Ajv from 'ajv';
import { describe, expect, it } from 'vitest';
import { sample, schema } from './helpers';

describe('sample-result.json', () => {
  it('validates against the result schema', () => {
    const ajv = new Ajv({ allErrors: true });
    const validate = ajv.compile(schema);
    const ok = validate(sample);
    expect(validate.errors ?? []).toEqual([]);
    expect(ok).toBe(true);
  });

  it('rejects a result missing a required key', () => {
    const ajv = new Ajv();
    const { faces: _faces, ...broken } = sample;
    expect(ajv.compile(schema)(broken)).toBe(false);
  });
});
