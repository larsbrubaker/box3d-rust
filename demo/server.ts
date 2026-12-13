// Serve only the Studio page and wasm-bindgen output.
import { join } from "node:path";
const server = Bun.serve({
  port: Number(process.env.PORT || 3001),
  async fetch(req) {
    const path = new URL(req.url).pathname;
    if (path === "/" || path === "/index.html") {
      return new Response(Bun.file(join(import.meta.dir,"index.html")));
    }
    if (path.startsWith("/public/pkg/")) {
      const file = Bun.file(join(import.meta.dir,path));
      if (await file.exists()) {
        return new Response(file,{headers:{"Cache-Control":"no-cache"}});
      }
    }
    return new Response("Not found",{status:404});
  },
});
console.log(`Box3D Studio running at http://localhost:${server.port}`);
