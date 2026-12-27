# Rocky in 3D

The website at rocky.sayedmowafi.dev: look around Rocky, drive it, play its moves, change its
colours, and compare the current legs with the enclosed-leg concept.

```bash
npm install
npm run dev      # http://localhost:5173
npm test         # the browser's walking controller against the Python one
npm run deploy   # Cloudflare Workers static hosting (needs `npx wrangler login` once)
```

After changing the CAD, the config or the moves, repack the 3D assets from the repo root:

```bash
PYTHONPATH=. uv run --with trimesh python web/export_assets.py
```

- `src/controller.js` is a port of `rocky/gait/generator.py` and `rocky/motion/controller.py`.
- `covers/` holds the enclosed-leg concept meshes, exported from Fusion. They aren't printable yet.
- `kit/` holds the first aid box concept, made by `cad/wip/first-aid-kit/build_kit.py`.
