# box3d-rust

A pure Rust port of [Box3D](https://github.com/erincatto/box3d), Erin Catto's 3D physics
engine for games, with cross-platform deterministic math and reference tests.

[![crates.io](https://img.shields.io/crates/v/box3d-rust.svg)](https://crates.io/crates/box3d-rust)
[![docs.rs](https://docs.rs/box3d-rust/badge.svg)](https://docs.rs/box3d-rust)
[![License](https://img.shields.io/badge/License-MIT-lightblue.svg)](LICENSE)
[![Live Demo](https://img.shields.io/badge/Live_Demo-Interactive-blue)](https://larsbrubaker.github.io/box3d-rust/)

## Box3D Studio

[Download Box3D Studio](https://github.com/larsbrubaker/box3d-rust/releases/latest)
for macOS, Windows or Linux, or choose **Install** in
[Rust Apps Launcher](https://github.com/larsbrubaker/Launcher/releases/latest) v0.1.5 or newer.
The desktop packages run without Rust or Git.

Click a tree row or press Tab to browse with the keyboard. Up and Down move
through visible rows. Right expands a category or enters it. Left returns to
the category or collapses it. Enter opens the highlighted scene. Press Esc or
click the viewport to use the arrow keys for movement again.

The native and WebGPU builds use the same [Rust app](demo/native), scene catalog,
agg-gui controls and renderer. Clone `agg-gui`, `agg-rust` and `tess2-rust` beside
`box3d-rust` or install Box3D Studio from the Rust Apps launcher. Run from the
repository root with a recent stable Rust toolchain.

```sh
cargo run --release --manifest-path demo/native/Cargo.toml
```

Browse 215 scenes across 23 categories in the sidebar. Open several categories
at once or choose **Expand all**, then click a scene. Try [Benchmark → Washer](https://larsbrubaker.github.io/box3d-rust/?scene=Benchmark%2FWasher)
for a rotating drum filled with cubes. The catalog includes all
211 registered upstream samples and four Studio extras. Some entries
have fewer controls and diagnostics than the C++ samples.

- Drag to orbit, right-drag to pan and scroll to zoom by 1.2× per notch. Click an axis for an aligned view.
- Ctrl-drag (or Command-drag) to grab a dynamic body. Shift-click to launch a sphere.
- Arrow keys or WASD drive the car or move a character. In Wagon, Up/Down or W/S change gait, Left/Right or A/D steer and Space halts. Space jumps in character scenes.
  Ctrl-drag moves shape B in manifold scenes and Shift-drag rotates it.
- Use Pause or Play for playback. Space also toggles playback outside movement
  scenes. Period advances one frame, R resets and F restores the camera.
  Playback uses a fixed 60 Hz simulation with four substeps. Activity colors awake
  bodies orange and sleeping bodies blue.
- System follows the window appearance and falls back to light when unavailable.
  Select Light or Dark in the bottom bar for a session override.

For a specific startup view set `BOX3D_SCENE` to a scene name or `Category/Scene` and `BOX3D_THEME` to
`system`, `light` or `dark`. Set `BOX3D_SCREENSHOT` to a PNG path to capture and exit.

## Demo Site

**[Follow the port live in your browser](https://larsbrubaker.github.io/box3d-rust/)**

[![box3d-rust demo](readme_hero.jpg)](https://larsbrubaker.github.io/box3d-rust/)

The page loads the Studio WebAssembly build with wasm-bindgen. It needs WebGPU.
Use `?scene=Benchmark/Spinner` to open a particular sample. The old TypeScript
registry remains a coverage fixture. The Pages artifact contains only the
bootstrap page, Studio module and its generated bindings.

### Upstream coverage

The reference submodule is pinned to
[upstream c49bcc6](https://github.com/erincatto/box3d/tree/c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3).
The Rust engine includes static-only queries, bounded mesh contacts, cached BVH bins,
thin-hull rejection, revised time-of-impact handling, motion-lock and tire joints,
and revolute spring torque limits. Both 900-step character traces and the
ragdoll and mesh-drop checks use this revision in both precision modes.

Ghost / Scenarios lets you cycle through nine tracks and five body shapes.
Manifold / Hull Ghost and Sphere Ghost offer 22 cases in total, with a toggle
for filtered or raw contacts. Ghost Oracle evaluates all eight terrain meshes
and includes a 500-pose scan. Hull Culling exposes sphere and support bounds.
Edge Axis Wedge searches for examples on three hulls. Wagon includes the five
grades, wave mesh, trees, logs, rocks, crates and curb. The registration audit
checks names. It cannot verify every sample control or diagnostic.

To list upstream changes and missing or renamed samples without moving the pin,
run the following from a checkout with the reference submodule initialized.

```sh
git -C box3d-cpp-reference fetch --no-tags origin HEAD
python3 scripts/check-upstream.py FETCH_HEAD
cargo test --manifest-path demo/native/Cargo.toml
```

The audit exits with a nonzero status for unmatched registrations. The Studio
tests load and step every scene, build render batches and validate the shader.
Debug builds use the smaller upstream counts for Spinner, Sleep and the Mesh
Drop benchmark.

> Part of the [rust-apps](https://github.com/larsbrubaker/rust-apps) suite — a collection of
> Rust graphics and geometry libraries by Lars Brubaker.

## Reference tests

Box3D was released by Erin Catto in June 2026. The pinned reference source lives in the
`box3d-cpp-reference/` submodule (`c49bcc6`), and this port follows the same
playbook that took [box2d-rust](https://github.com/larsbrubaker/box2d-rust) to completion:
whole modules in dependency order, each landing with its portion of the upstream C test
suite.

| Area | Ported | Tests |
|---|---|---|
| Foundation: math_functions (Vec3/Quat/Matrix3), core/constants | ✅ | ✅ (test_math.c) |
| Foundation: id, bitset, id_pool, table (container → Vec) | ✅ | ✅ (test_id/bitset/table.c) |
| Collision: aabb, distance (GJK/TOI) | ✅ | ✅ (test_collision AABB + test_distance.c) |
| Collision: hull, geometry, manifolds, mesh, height_field, compound, dynamic_tree | ✅ | ✅ (test_hull/shape/compound/height_field + authored) |
| Broad phase: proxy ops, move buffer (pair update deferred to world) | ✅ | ✅ (authored proxy tests) |
| Dynamics: body/shape lifecycle, contact lifecycle, constraint graph, solver sets | ✅ | ✅ (test_body + authored world tests) |
| Dynamics: islands — link, merge, split, sleep/wake | ✅ | ✅ (authored sleep/split tests) |
| Joints: distance, motor, parallel, prismatic, revolute, spherical, weld, wheel | ✅ | ✅ (test_joint.c) |
| Solver: parallel contact solve, sub-step pipeline, sleeping, CCD/bullets, sensors, hit events | ✅ | ✅ (test_world.c) |
| Narrow phase: mesh/height-field contacts (mesh_contact.c) | ✅ | ✅ (TestMeshDrop + authored) |
| World API: queries, casts, explode, character mover | ✅ | ✅ (test_body_query.c, test_mover.c) |
| Dynamic character mover (samples/dynamic_mover.cpp as library code), save/restore | ✅ | ✅ (C sample trace + authored) |
| Shape/Body public API (filters, materials, geometry set, per-shape queries) | ✅ | ✅ (test_shape.c, test_body.c) |
| Determinism: bit-exact vs the C scalar build (both precision modes), but for the departures listed in `CLAUDE.md` under "Ahead of C" | ✅ | ✅ (test_determinism.c) |
| Large world mode (`double-precision` feature = `BOX3D_DOUBLE_PRECISION`) | ✅ | ✅ (test_large_world.c) |
| API completeness: introspection accessors, kinematic targets, wind | ✅ | ✅ (WorldTest/BodyTest remainders) |
| Debug draw (b3DebugDraw / b3World_Draw) | ✅ | ✅ (authored) |
| Snapshots and recording/replay | ✅ | ✅ (test_recording.c) |

Use `World::begin_step` and `TaskBatch::continue_step` to pull the broad phase,
collision, solve and sensor stages. Dropping a batch finishes the step.
Native Studio requests up to eight workers. Use `world_set_worker_count` to
enable the native pool in another host. Integration and large graph-colored
contact groups run in parallel. Other stages and browser scheduling run
serially. The solver commits contact velocities in graph order.

Four-lane arithmetic uses SSE2, NEON or WebAssembly SIMD128 when enabled.
AVX2 accelerates eight-lane hull support queries on compatible x86-64 CPUs.
Contact groups retain four lanes. Run `cargo test --features scalar` to
exercise the reference path.

The Rust recording format keeps the bundled replay readable. On 64-bit hosts
`RecPlayer::create` also reads upstream 8.11 recordings with the matching
precision and snapshot layout. Use `recording::export_upstream` to convert
Rust recordings for C replay. Per-axis body locks have no equivalent in the
upstream body format and cause export to return `None`. The fixtures in
`src/recording/fixtures` come from `scripts/c_trace/recording.c` compiled
against the pinned reference, with and without the populated-world argument.

## Quick start

```toml
[dependencies]
box3d-rust = "0.5"
# Optional: large-world positions (mirrors BOX3D_DOUBLE_PRECISION)
# box3d-rust = { version = "0.5", features = ["double-precision"] }
```

```rust
use box3d_rust::body::create_body;
use box3d_rust::geometry::Sphere;
use box3d_rust::hull::make_box_hull;
use box3d_rust::shape::{create_hull_shape, create_sphere_shape};
use box3d_rust::types::{default_body_def, default_shape_def, default_world_def, BodyType};
use box3d_rust::world::World;
use box3d_rust::{Pos, VEC3_ZERO};

fn main() {
    let mut world = World::new(&default_world_def());

    let mut ground_def = default_body_def();
    ground_def.type_ = BodyType::Static;
    let ground = create_body(&mut world, &ground_def);

    let mut ball_def = default_body_def();
    ball_def.type_ = BodyType::Dynamic;
    ball_def.position = Pos {
        x: 0.0 as _,
        y: 0.5 as _,
        z: 0.0 as _,
    };
    let ball = create_body(&mut world, &ball_def);

    let shape_def = default_shape_def();
    let ground_hull = make_box_hull(5.0, 0.5, 5.0);
    create_hull_shape(&mut world, ground, &shape_def, &ground_hull.base);

    let mut ball_shape = default_shape_def();
    ball_shape.density = 1.0;
    create_sphere_shape(
        &mut world,
        ball,
        &ball_shape,
        &Sphere {
            center: VEC3_ZERO,
            radius: 0.5,
        },
    );

    // 60 Hz, 1 sub-step
    world.step(1.0 / 60.0, 1);
}
```

## Porting principles

- **Exact behavioral match** — same algorithms, same `f32` arithmetic, same edge cases as the C
  source. Floating-point operations are never reordered or "improved". The few deliberate
  fixes ahead of C are listed in `CLAUDE.md`.
- **Determinism preserved** — Box3D's hand-rolled `b3Atan2` and `b3ComputeCosSin` (built for
  cross-platform determinism) are ported bit-for-bit, never replaced with std functions.
- **Tests ported too** — every module lands together with its portion of the C test suite.
- **No stubs** — no `todo!()`, no placeholders; modules are ported whole, in dependency order.
- **Large world mode** — the `double-precision` cargo feature mirrors `BOX3D_DOUBLE_PRECISION`.

The approach follows
[HOW_WE_PORTED_CLIPPER2.md](https://github.com/larsbrubaker/clipper2-rust/blob/main/HOW_WE_PORTED_CLIPPER2.md)
and the completed [box2d-rust](https://github.com/larsbrubaker/box2d-rust) port.

## API style

The public API is a direct C-mirror (same shapes, defs, and call patterns as Box3D /
[box2d-rust](https://github.com/larsbrubaker/box2d-rust)), not a Rust-ergonomic wrapper. A thin
ergonomic layer may be considered later if downstream users ask for one.

## Development

```bash
# Clone with the C reference submodule
git clone --recurse-submodules https://github.com/larsbrubaker/box3d-rust.git

# Run tests (both precision modes)
cargo test
cargo test --features double-precision

# Full pre-commit gauntlet: file lengths, tests, fmt, clippy, build
./scripts/pre-commit-check.ps1   # or .sh
```

### Demo site

The demo site (`demo/`) runs the port in the browser via WebAssembly.

The quickest way to see it — builds the wasm and serves the demo at
`http://localhost:3001`, opening your browser:

```
run_demo.cmd      # Windows (double-click or run from a terminal)
./run_demo.sh     # Linux / macOS
```

Or drive the steps yourself:

```bash
cd demo
bun install
bun run build:wasm   # wasm-pack build (once, and after Rust changes)
bun run dev          # dev server at http://localhost:3001, rebuilds wasm on Rust edits
```

Deployed automatically to GitHub Pages on push to `main`.

## Acknowledgments

- [Erin Catto](https://github.com/erincatto) — Box3D author
- [MatterHackers](https://www.matterhackers.com/) — sponsoring the port
- Ported with [Claude Code](https://claude.com/claude-code)
