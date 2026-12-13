// Publish only Studio and the wasm-bindgen glue it imports. In particular,
// never ship old Three.js bundles or the recording utility's separate module.
import { mkdirSync, copyFileSync, cpSync, rmSync } from "node:fs";
import { join } from "node:path";
const root = import.meta.dir;
const dist = join(root, "dist");
const pkg = join(root, "public/pkg");
const out = join(dist, "public/pkg");
rmSync(dist, { recursive: true, force: true });
mkdirSync(out, { recursive: true });
copyFileSync(join(root, "index.html"), join(dist, "index.html"));
for (const file of ["box3d_native.js", "box3d_native_bg.wasm"]) {
  copyFileSync(join(pkg, file), join(out, file));
}
cpSync(join(pkg, "snippets"), join(out, "snippets"), { recursive: true });
