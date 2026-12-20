import http from 'node:http';
import { execFile } from 'node:child_process';
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const routeBin = process.env.CHITRI_ROUTE ?? path.resolve(here, '../core/build/route');
const port = Number(process.env.PORT ?? 8787);
const MAX_BODY = 1 << 20;

let lastResult = null;

function readBody(req) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    let size = 0;
    req.on('data', (c) => {
      size += c.length;
      if (size > MAX_BODY) {
        reject(new Error('body too large'));
        req.destroy();
        return;
      }
      chunks.push(c);
    });
    req.on('end', () => resolve(Buffer.concat(chunks).toString('utf8')));
    req.on('error', reject);
  });
}

function run(args) {
  return new Promise((resolve, reject) => {
    execFile(routeBin, args, { timeout: 60_000, maxBuffer: 1 << 24 }, (err, _stdout, stderr) => {
      if (err) reject(new Error(stderr || err.message));
      else resolve();
    });
  });
}

async function route(body) {
  const dir = await mkdtemp(path.join(tmpdir(), 'chitri-'));
  try {
    const params = path.join(dir, 'params.json');
    const out = path.join(dir, 'result.json');
    await writeFile(params, body);
    try {
      await run(['--params', params, '--out', out]);
    } catch (e) {
      // route exits 1 for an unverified result but still writes it; the UI shows why
      const written = await readFile(out, 'utf8').catch(() => null);
      if (written === null) throw e;
      return written;
    }
    return await readFile(out, 'utf8');
  } finally {
    await rm(dir, { recursive: true, force: true });
  }
}

function send(res, status, body, type = 'text/plain') {
  res.writeHead(status, { 'content-type': type });
  res.end(body);
}

const server = http.createServer(async (req, res) => {
  try {
    if (req.method === 'POST' && req.url === '/api/route') {
      const body = await readBody(req);
      JSON.parse(body);
      lastResult = await route(body);
      send(res, 200, lastResult, 'application/json');
    } else if (req.method === 'GET' && req.url === '/api/result') {
      if (lastResult === null) send(res, 404, 'no result yet');
      else send(res, 200, lastResult, 'application/json');
    } else {
      send(res, 404, 'not found');
    }
  } catch (e) {
    send(res, 500, e instanceof Error ? e.message : String(e));
  }
});

server.listen(port, () => console.log(`route server on :${port}, binary ${routeBin}`));
