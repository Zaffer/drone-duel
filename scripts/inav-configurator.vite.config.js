// INAV Configurator's main window, built as a static web page. scripts/setup-inav-configurator.sh
// copies this into external/inav-configurator/.web-build/, beside the vite it runs, and builds
// the checkout one folder up into external/inav-configurator/dist/.
//
// It is the renderer half of the app's own vite.main-renderer.config.js, without electron-forge:
// the page is the configurator's index.html and its code is the same; every Node or Electron
// thing it asks for goes through window.electronAPI, which web/src/inav-configurator-shim.ts
// defines in the page instead of Electron's preload.
import { resolve } from 'node:path';
import inject from '@rollup/plugin-inject';
import { defineConfig } from 'vite';

const ROOT = resolve(import.meta.dirname, '..');

// Packages of the app's main process. Its window imports none of them; one that ever creeps in
// fails the build, rather than bundle Node code the page cannot run.
const ELECTRON_ONLY = ['electron', 'serialport', 'usb', '@electron/remote', 'electron-store'];

export default defineConfig({
  root: ROOT,
  base: './',
  // No public folder: resources/public is the main process's (its SITL binaries).
  publicDir: false,
  assetsInclude: ['**/*.gltf', '**/*.glb'],
  build: {
    outDir: resolve(ROOT, 'dist'),
    emptyOutDir: true,
    assetsInlineLimit: Number.MAX_SAFE_INTEGER,
    chunkSizeWarningLimit: 10240,
    reportCompressedSize: false,
  },
  plugins: [
    inject({ $: 'jquery', jQuery: 'jquery' }),
    {
      name: 'inav-web:no-electron',
      enforce: 'pre',
      resolveId(id, importer) {
        if (ELECTRON_ONLY.some((m) => id === m || id.startsWith(`${m}/`))) {
          this.error(`${id} (imported by ${importer}) is Electron's, not the page's`);
        }
        return null;
      },
    },
  ],
  resolve: { preserveSymlinks: true },
  clearScreen: false,
});
