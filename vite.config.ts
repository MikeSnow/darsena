import { defineConfig } from 'vitest/config';

const AISLAMIENTO = { 'Cross-Origin-Opener-Policy': 'same-origin', 'Cross-Origin-Embedder-Policy': 'require-corp' };

export default defineConfig({
  // rutas relativas: sirve igual en GitHub Pages, dentro de Próxima (submódulo) y en el APK
  base: './',
  worker: { format: 'es' },
  // los .wasm de MuJoCo y de Zenoh se sirven tal cual (preempaquetarlos los rompe)
  optimizeDeps: {
    exclude: ['@mujoco/mujoco', '@eclipse-zenoh/zenoh-ts'],
    // …pero sus dependencias CommonJS sí, para que el navegador las pueda importar como ESM
    include: ['@eclipse-zenoh/zenoh-ts > channel-ts', '@eclipse-zenoh/zenoh-ts > typed-duration', '@eclipse-zenoh/zenoh-ts > @thi.ng/leb128', '@eclipse-zenoh/zenoh-ts > base64-arraybuffer', '@eclipse-zenoh/zenoh-ts > tslog', '@eclipse-zenoh/zenoh-ts > uuid'],
  },
  build: { target: 'es2022', chunkSizeWarningLimit: 2000 },
  // aislamiento de origen cruzado también en desarrollo: SharedArrayBuffer, Atomics.wait y MuJoCo multihilo
  server: { port: 5175, headers: AISLAMIENTO },
  preview: { headers: AISLAMIENTO },
  // algunas pruebas simulan media órbita o minutos de física: en la CI tardan más que los 5 s por defecto
  test: { testTimeout: 60000, setupFiles: ['./src/modelos/lectorNode.ts'] },
});
