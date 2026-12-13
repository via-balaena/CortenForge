# The tube on its mandrel, live on CUDA

A silicone tube, 120 mm long with a 10 mm bore, has a mandrel 1.1 times its bore pushed into it.
This is plan §15b's case 0 (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, Leg 0's run): the insertion takes ten shear periods,
then holds for 0.2 s, 1.235 s of simulated time in all.

The explicit solver (`sim-soft-explicit`) steps it on the CUDA executor (`sim-cuda`), bit for bit with its CPU
executor at f32. Stepping runs on a thread of its own, paced to the wall clock, and the window draws the newest state
about 60 times a second:

- the tube's surface, coloured by hoop stretch: blue at rest, through white, to red at the mandrel's 10 %;
- the mandrel at its pose;
- simulated time, wall time and their ratio. At 1 or more it plays in real time; below 1 it plays in slow motion
  and says so.

The run starts once the window has drawn for about a second, while its shaders compile. R runs it again.

```
cargo run --release -p example-sim-soft-explicit-tube-live -- [10k|50k|100k] [--speed X] [--max]
```

- `10k` (the default), `50k`, `100k`: the tube's mesh, from 2 304 to 19 712 nodes.
- `--speed X` paces the run at X times real time; 1 by default.
- `--max` runs it unpaced, as fast as it goes, to show the headroom.

It needs an NVIDIA GPU and its driver; no CUDA toolkit.

## Measured (RTX 4070 Ti, 2026-12-13)

| Mesh | Paced | Simulated over wall | Frames a second drawn |
|---|---|---|---|
| 10k | 1× | 1.00, keeping time | 221–224 |
| 10k | unpaced | 1.11 | 220 |
| 50k | 1× | 0.37–0.38, slow motion | 220–221 |

The 10k run plays in real time with a margin of about a tenth. Headless, without the window and its 60 frames a second
of reads, it runs at 1.26–1.28 times real time (`sim-cuda`'s `tube_timing` example).
