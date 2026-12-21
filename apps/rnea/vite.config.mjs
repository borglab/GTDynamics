import { existsSync, readFileSync } from 'node:fs';
import Vue from '@vitejs/plugin-vue';
import { defineConfig } from 'vite';
import paperMath from '../shared/paper/mathPlugin.mjs';

// Optional local mesh inspection. Never ship third-party mesh data to Pages.
const local = new URL('./.cache/links.json', import.meta.url);
export default defineConfig(({ command }) => ({
  base: './',
  plugins: [paperMath(), Vue(), {
    name: 'rnea-local-geometry',
    resolveId(id) { if (id === 'virtual:rnea-links') return '\0' + id; },
    load(id) {
      if (id !== '\0virtual:rnea-links') return;
      if (command !== 'serve' || !existsSync(local)) return 'export default null';
      return 'export default ' + JSON.stringify(JSON.parse(readFileSync(local, 'utf8')));
    },
  }],
}));
