import { defineConfig } from 'vite'

// Preserve the request Host/Origin pair: the API enforces same-origin writes.
export default defineConfig({
  server: {
    host: '127.0.0.1',
    port: 5173,
    strictPort: true,
    cors: false,
    proxy: { '/api/': { target: `http://127.0.0.1:${process.env.MRP_STUDIO_API_PORT || 8765}`, changeOrigin: false } },
  },
})
