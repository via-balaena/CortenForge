# CortenForge Examples

## Interactive Tutorial & Sandbox (`cortenforge-lab`)

All visual interactive examples live inside one curated Bevy + egui application covering all five CortenForge domains across 15 playable tutorial challenges:

```bash
cargo run -p cortenforge-lab --release
```

See [`examples/cortenforge-lab/README.md`](cortenforge-lab/README.md) for the full 5-chapter level guide and controls.

## Directory Structure

```text
examples/
  cortenforge-lab/     Unified interactive Bevy + egui tutorial & sandbox (15 levels, 5 chapters)
  fundamentals/
    sim-cpu/           22 headless MuJoCo physics stress-test validators
  sdf-physics/
    gpu/               GPU SDF hockey benchmark
  sim-soft/            10 headless implicit soft-body FEM validators & benchmarks
  sim-soft-explicit/   Live CUDA explicit soft-body viewer (`tube-live`)
  mesh/                10 headless mesh-processing demos & stress tests
  cast/                Headless mold-casting validator (`wheel`)
  integration/         End-to-end trike mass-budget & assembly validator (`trike-mass-budget`)
```

## Headless CI Validators

Every headless validator crate under `examples/` declares `[package.metadata.cortenforge] example_kind = "validator"` (or `"demo"`) and is discovered and run red-or-green by:

```bash
cargo run -p xtask --release -- run-validators
```

## Standalone CUDA Live Viewer

- `examples/sim-soft-explicit/tube-live` (`example-sim-soft-explicit-tube-live`) — real-time explicit soft-body CUDA viewer (requires an NVIDIA GPU and driver).
