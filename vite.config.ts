import { defineConfig } from 'vite';

export default defineConfig({
  // rutas relativas: sirve igual en GitHub Pages, dentro de Próxima (submódulo) y en el APK
  base: './',
  worker: { format: 'es' },
  // los .wasm de MuJoCo y de Zenoh se sirven tal cual (preempaquetarlos los rompe)
  optimizeDeps: { exclude: ['@mujoco/mujoco', '@eclipse-zenoh/zenoh-ts'] },
  build: { target: 'es2022', chunkSizeWarningLimit: 2000 },
  server: { port: 5175 },
});
