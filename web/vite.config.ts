import { defineConfig } from 'vite';

const apiTarget = process.env.CHITRI_API ?? 'http://localhost:8787';

export default defineConfig({
  build: { target: 'es2022' },
  server: { proxy: { '/api': apiTarget } },
});
