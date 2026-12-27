import { defineConfig } from 'vite';
import { viteSingleFile } from 'vite-plugin-singlefile';

export default defineConfig(({ mode }) => {
  const isSingleFile = mode === 'singlefile';
  return {
    base: './',
    plugins: isSingleFile ? [viteSingleFile()] : [],
    assetsInclude: ['**/*.glb'],
    build: {
      outDir: isSingleFile ? 'dist-single' : 'dist',
      assetsInlineLimit: isSingleFile ? 100 * 1024 * 1024 : 4096,
      chunkSizeWarningLimit: 20000,
    },
  };
});
