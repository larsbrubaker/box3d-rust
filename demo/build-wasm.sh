#!/bin/sh
cd "$(dirname "$0")/native"
wasm-pack build --target web --out-dir ../public/pkg --no-typescript
