import react from '@vitejs/plugin-react';
import { defineConfig } from 'vite';
import { resolveBackendUrl } from './config/backend';

const backendUrl = resolveBackendUrl(process.env.VITE_API_BASE_URL ?? process.env.API_BASE_URL);

// https://vite.dev/config/
export default defineConfig({
  plugins: [react()],
  server: {
    // Proxy API routes to the Go API in dev mode.
    // Production serves the built SPA from the API process at the same origin;
    // setting VITE_API_BASE_URL (or API_BASE_URL) still works locally and in Docker.
    // Every domain router is mounted under /api/v1 on the backend.
    proxy: {
      '/api/v1': backendUrl,
      '/healthz': backendUrl,
    },
  },
});
