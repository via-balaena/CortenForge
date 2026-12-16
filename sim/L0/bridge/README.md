# cortenforge-sim-bridge

Layer-0 adapter bridging the pure-Rust physics engine with CortenForge nalgebra views, CSG SDF plugins, biomechanical muscle plugins, parameter Jacobians, validation trackers, and test fixtures

In code, this crate is `sim_bridge`.

This crate is part of [CortenForge](https://github.com/via-balaena/CortenForge), a Rust SDK for mechatronics and simulation. Most applications depend on the [`cortenforge`](https://crates.io/crates/cortenforge) crate instead, which brings in the rest of the SDK.

Licensed under the Apache License, Version 2.0. The license text ships with this crate in `LICENSE-APACHE`, with a `NOTICE` that carries the disclaimer and upstream notices.

Portions of this crate are ported from [OpenSim](https://github.com/opensim-org/opensim-core), translated to Rust and changed. Those portions are licensed under the Apache License, Version 2.0; `NOTICE` carries OpenSim's copyright and attribution notices. CortenForge is not affiliated with or endorsed by Stanford University or the OpenSim project.
