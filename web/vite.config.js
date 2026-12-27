import { defineConfig } from 'vite'

// No long-lived cache rule in public/_headers: it also applies to 404s, so a page opened while a
// deploy is still rolling out would keep a missing file for as long as the rule says.
export default defineConfig({ build: { target: 'es2022', assetsDir: 'static', chunkSizeWarningLimit: 900 } })
