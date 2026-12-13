# The tube on its mandrel, live on CUDA

A silicone tube, 120 mm long, 40 mm across, with a bore 20 mm across, has a mandrel 1.1 times its bore pushed into
it. This is plan §15b's case 0 (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, Leg 0's run): the insertion takes ten shear periods,
then holds for 0.2 s, 1.235 s of simulated time in all.

The explicit solver (`sim-soft-explicit`) steps it on the CUDA executor (`sim-cuda`), bit for bit with its CPU
executor at f32. Stepping runs on a thread of its own, paced to the wall clock, and hands the window a new state 60
times a second. The window shows:

- the tube's surface, coloured by hoop stretch, how far each point is pulled out around the axis: blue at rest,
  through white, to red at 5 %. The bore is stretched to the mandrel's 10 %; the outer wall reaches about 3 %.
- the mandrel at its pose;
- simulated time, wall time and their ratio. It says "slow motion" below real time, and "behind" when it falls behind
  the pace asked for.

The run starts once the window has drawn for about a second, while its shaders compile. R runs it again.

```
cargo run --release -p example-sim-soft-explicit-tube-live -- [10k|50k|100k] [--speed X | --max]
```

- `10k` (the default), `50k`, `100k`: the tube's mesh, from 2 304 to 19 712 nodes.
- `--speed X` paces the run at X times real time; 1 by default; positive and finite.
- `--max` runs it unpaced, as fast as it goes, to show the headroom.

It needs an NVIDIA GPU and its driver; no CUDA toolkit. Without a device the window says so.

## Measured (RTX 4070 Ti, 2026-12-13)

| Mesh | Paced | Simulated over wall | New states drawn a second | Window frames a second |
|---|---|---|---|---|
| 10k | 1× | 1.00, keeping time | 61 | 224 |
| 10k | unpaced | 1.11 | 61 | 219 |
| 50k | 1× | 0.39, slow motion | 60 | 220 |

The 10k run plays in real time with a margin of about a tenth. Headless, without the window and its 60 reads a second,
it runs at 1.26–1.28 times real time (`sim-cuda`'s `tube_timing` example). The window redraws about 220 times a second;
the state it draws changes 60 times a second.
