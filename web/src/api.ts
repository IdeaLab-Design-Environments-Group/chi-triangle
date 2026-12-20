import type { RouteParams, RouteResult } from './types';

async function readJson(res: Response): Promise<RouteResult> {
  if (!res.ok) throw new Error((await res.text()) || `HTTP ${res.status}`);
  return (await res.json()) as RouteResult;
}

export async function loadInitial(): Promise<RouteResult> {
  try {
    const res = await fetch('/api/result');
    if (res.ok && (res.headers.get('content-type') ?? '').includes('json')) return (await res.json()) as RouteResult;
  } catch {
    // server not up: fall back to the sample
  }
  return readJson(await fetch('/sample-result.json'));
}

export async function solve(params: RouteParams): Promise<RouteResult> {
  const res = await fetch('/api/route', {
    method: 'POST',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify(params),
  });
  return readJson(res);
}
