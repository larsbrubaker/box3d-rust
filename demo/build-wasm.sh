#!/bin/sh
cd "$(dirname "$0")/native"
export CARGO_TARGET_WASM32_UNKNOWN_UNKNOWN_RUSTFLAGS="-C target-feature=+simd128"
wasm-pack build --target web --out-dir ../public/pkg --no-typescript
