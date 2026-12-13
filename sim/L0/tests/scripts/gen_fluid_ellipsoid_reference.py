#!/usr/bin/env python3
"""Generate ellipsoid and inertia-box fluid parity golden data from MuJoCo 3.5.0.

Run it with the unfused oracle's own interpreter:

    <workdir>/venv/bin/python -I sim/L0/tests/scripts/gen_fluid_ellipsoid_reference.py \\
        sim/L0/tests/assets/golden/fluid/ellipsoid.json

It refuses any other interpreter, as gen_census_golden.py does: the PyPI wheel
fuses multiply-adds.

Each scene records its MJCF, initial velocity, MuJoCo's geom_fluid, D_rownnz,
D_rowadr, D_colind, initial forward qfrc_fluid and qacc, and at checkpoints up
to step 300 the step's qDeriv, qpos and qvel plus forward qfrc_fluid at that
state, all stored as 16-digit IEEE-754 hex bit strings (ledgers L424, L447).
"""

import json
import os
import struct
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_census_golden import ints, oracle  # noqa: E402

CHECKPOINTS = (1, 2, 3, 10, 50, 100, 200, 300)

SCENES = (
    (
        "box_ellipsoid_euler",
        """<mujoco>
  <option timestep="0.002" integrator="Euler" density="1.2" viscosity="0.0018" wind="1.3 -0.7 0.4"/>
  <worldbody>
    <body name="b" pos="0 0 1">
      <freejoint/>
      <geom type="box" size="0.15 0.25 0.35" fluidshape="ellipsoid"/>
    </body>
  </worldbody>
</mujoco>""",
        [0.4, -0.3, 0.2, 1.1, -0.8, 0.6],
    ),
    (
        "box_ellipsoid_implicitfast",
        """<mujoco>
  <option timestep="0.002" integrator="implicitfast" density="1.2" viscosity="0.0018" wind="1.3 -0.7 0.4"/>
  <worldbody>
    <body name="b" pos="0 0 1">
      <freejoint/>
      <geom type="box" size="0.15 0.25 0.35" fluidshape="ellipsoid"/>
    </body>
  </worldbody>
</mujoco>""",
        [0.4, -0.3, 0.2, 1.1, -0.8, 0.6],
    ),
    (
        "turned_box_custom_fluidcoef_implicitfast",
        """<mujoco>
  <option timestep="0.002" integrator="implicitfast" density="1.2" viscosity="0.0018" wind="1.3 -0.7 0.4"/>
  <worldbody>
    <body name="b" pos="0 0 1" euler="10 -20 30">
      <freejoint/>
      <geom type="box" pos="0.1 -0.05 0.2" euler="15 25 -35" size="0.15 0.25 0.35" fluidshape="ellipsoid" fluidcoef="0.6 0.2 1.4 0.9 1.1"/>
    </body>
  </worldbody>
</mujoco>""",
        [0.4, -0.3, 0.2, 1.1, -0.8, 0.6],
    ),
    (
        "off_com_capsule_from_rest_euler",
        """<mujoco>
  <option timestep="0.002" integrator="Euler" density="1.2" viscosity="0.0018" wind="0 0 0"/>
  <worldbody>
    <body name="a" pos="-1 0 1">
      <freejoint/>
      <geom type="sphere" size="0.1"/>
    </body>
    <body name="b" pos="1 0 1">
      <freejoint/>
      <geom type="sphere" pos="-0.1 0 0" size="0.08"/>
      <geom type="capsule" pos="0.2 -0.15 0.1" euler="20 -30 15" size="0.06 0.18" fluidshape="ellipsoid"/>
    </body>
  </worldbody>
</mujoco>""",
        [0.0] * 12,
    ),
    (
        "off_com_capsule_and_inertia_box_implicitfast",
        """<mujoco>
  <option timestep="0.002" integrator="implicitfast" density="1.2" viscosity="0.0018" wind="1.3 -0.7 0.4"/>
  <worldbody>
    <body name="a" pos="-1 0 1">
      <freejoint/>
      <geom type="sphere" size="0.1"/>
    </body>
    <body name="b" pos="1 0 1">
      <freejoint/>
      <inertial pos="0 0 0" mass="1.5" diaginertia="0.02 0.03 0.04"/>
      <geom type="capsule" pos="0.2 -0.15 0.1" euler="20 -30 15" size="0.06 0.18" fluidshape="ellipsoid"/>
    </body>
  </worldbody>
</mujoco>""",
        [0.1, 0.2, 0.3, 0.1, -0.1, 0.2, 0.4, -0.3, 0.2, 1.1, -0.8, 0.6],
    ),
    (
        "anisotropic_inertia_box_and_ellipsoid_implicit",
        """<mujoco>
  <option timestep="0.002" integrator="implicit" density="1.2" viscosity="0.0018" wind="1.3 -0.7 0.4"/>
  <worldbody>
    <body name="a" pos="-1 0 1" euler="12 -18 24">
      <freejoint/>
      <geom type="box" size="0.13 0.19 0.27" euler="15 -25 35"/>
    </body>
    <body name="b" pos="1 0 1">
      <freejoint/>
      <geom type="ellipsoid" size="0.05 0.17 0.12" fluidshape="ellipsoid" fluidcoef="1.2 0.1 1.5 0.9 1.1"/>
    </body>
  </worldbody>
</mujoco>""",
        [0.4, -0.1, 0.3, 0.7, -0.5, 0.6, -1.87, -1.13, 0.03, 0.8, -0.6, 0.4],
    ),
    (
        "sub_minval_kutta_lift_implicit",
        """<mujoco>
  <option timestep="0.002" integrator="implicit" gravity="0 0 0" density="1.2" viscosity="0" wind="0 0 0"/>
  <worldbody>
    <body name="b" pos="0 0 1">
      <freejoint/>
      <geom type="box" size="0.15 0.25 0.35" fluidshape="ellipsoid" fluidcoef="0 0 0 1.0 0"/>
    </body>
  </worldbody>
</mujoco>""",
        [5e-16, 0.0, 0.0, 0.0, 0.0, 0.0],
    ),
    (
        "anisotropic_one_ulp_edges_implicit",
        """<mujoco>
  <option timestep="0.002" integrator="implicit" density="1.2" viscosity="0.0018" wind="0 0 0"/>
  <worldbody>
    <body name="a" pos="-1 0 1">
      <freejoint/>
      <inertial pos="0 0 0" mass="1.5" diaginertia="0.01 0.03 0.036"/>
      <geom type="sphere" size="0.05"/>
    </body>
    <body name="b" pos="1 0 1">
      <freejoint/>
      <geom type="ellipsoid" size="0.05 0.17 0.12" fluidshape="ellipsoid" fluidcoef="1.2 0.1 1.5 0.0 0.0"/>
    </body>
  </worldbody>
</mujoco>""",
        [0.4, 0.6, 0.3, 1.3, -0.5, 0.6, -1.87, -1.13, 0.03, 0.0, 0.0, 0.0],
    ),
)


def hexes(a):
    return [f"{struct.unpack('<Q', struct.pack('<d', float(x)))[0]:016x}"
            for x in np.asarray(a, dtype=float).ravel()]


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out_path = os.path.abspath(sys.argv[1])
    built = oracle()
    cases = []
    for name, xml, qvel0 in SCENES:
        m = mujoco.MjModel.from_xml_string(xml)
        d0 = mujoco.MjData(m)
        d0.qvel[:] = qvel0
        mujoco.mj_forward(m, d0)

        d = mujoco.MjData(m)
        d.qvel[:] = qvel0
        steps = []
        want = set(CHECKPOINTS)
        for k in range(1, max(CHECKPOINTS) + 1):
            mujoco.mj_step(m, d)
            if k in want:
                df = mujoco.MjData(m)
                df.qpos[:] = d.qpos
                df.qvel[:] = d.qvel
                mujoco.mj_forward(m, df)
                steps.append({
                    "step": k,
                    "qDeriv": hexes(d.qDeriv),
                    "qpos": hexes(d.qpos),
                    "qvel": hexes(d.qvel),
                    "qfrc_fluid": hexes(df.qfrc_fluid),
                })
        cases.append({
            "name": name,
            "xml": xml,
            "qvel0": [float(x) for x in qvel0],
            "geom_fluid": [hexes(row) for row in m.geom_fluid],
            "D_rownnz": ints(m.D_rownnz),
            "D_rowadr": ints(m.D_rowadr),
            "D_colind": ints(m.D_colind),
            "t0_qfrc_fluid": hexes(d0.qfrc_fluid),
            "t0_qacc": hexes(d0.qacc),
            "steps": steps,
        })
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump({"oracle": built, "cases": cases}, f, separators=(",", ":"), sort_keys=True)
        f.write("\n")
    print(f"{len(cases)} cases -> {out_path}")


if __name__ == "__main__":
    main()
