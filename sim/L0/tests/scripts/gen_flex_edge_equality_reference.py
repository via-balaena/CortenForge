#!/usr/bin/env python3
"""Generate flex edge-equality 20-step parity golden data from MuJoCo 3.5.0.

Run it with the unfused oracle's own interpreter:

    <workdir>/venv/bin/python -I sim/L0/tests/scripts/gen_flex_edge_equality_reference.py \\
        sim/L0/tests/assets/golden/flex/edge_equality.json

It refuses any other interpreter, as gen_census_golden.py does: the PyPI wheel
fuses multiply-adds.

Scenes (20 steps each, IEEE-754 hex bit strings; ledgers L473, L443):
- fx01_flex_edge_equality_beside_muscles: a 3-vertex 2D flex with slanted rest
  edges and `<equality><flex flex="f"/></equality>` beside two limited hinges
  driven by muscles whose `lengthrange` is computed at compile time (22 state
  entries: nq=11, nv=11);
- grid_edge_equality_on_box: a 3x3 `<flexcomp type="grid">` (`dim="2"`, radius
  0.01, spacing 0.06, `<edge equality="true"/>`) dropped 0.005 onto a box;
- grid_edge_equality_on_mesh: the same 3x3 grid dropped 0.005 onto a cube mesh
  geom (midphase enabled);
- grid_edge_equality_on_mesh_no_midphase: the same cube mesh scene with
  `<flag midphase="disable"/>`.
"""

import json
import os
import struct
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_census_golden import oracle  # noqa: E402

CUBE_MESH = """
  <asset>
    <mesh name="cube" vertex="-0.3 -0.3 -0.1  0.3 -0.3 -0.1  0.3 0.3 -0.1  -0.3 0.3 -0.1
                              -0.3 -0.3  0.1  0.3 -0.3  0.1  0.3 0.3  0.1  -0.3 0.3  0.1"/>
  </asset>"""

SCENES = (
    (
        "fx01_flex_edge_equality_beside_muscles",
        """<mujoco>
  <option timestep="0.002" integrator="implicitfast"/>
  <worldbody>
    <body name="a1" pos="-0.6 0 0.5">
      <joint name="h1" type="hinge" axis="0 1 0" limited="true" range="-0.8 0.8"/>
      <geom type="capsule" fromto="0 0 0 0.25 0 0" size="0.03" mass="1"/>
      <body name="a2" pos="0.25 0 0">
        <joint name="h2" type="hinge" axis="0 1 0" limited="true" range="-0.7 0.7"/>
        <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.025" mass="0.8"/>
      </body>
    </body>
    <body name="v0" pos="0 0 0.50"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/></body>
    <body name="v1" pos="0.07 0.11 0.63"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/></body>
    <body name="v2" pos="-0.13 0.19 0.67"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/></body>
  </worldbody>
  <deformable>
    <flex name="f" dim="2" body="v0 v1 v2" element="0 1 2" radius="0.01">
      <contact selfcollide="none"/>
      <edge damping="1"/>
    </flex>
  </deformable>
  <equality>
    <flex flex="f"/>
  </equality>
  <actuator>
    <muscle name="m1" joint="h1"/>
    <muscle name="m2" joint="h2"/>
  </actuator>
</mujoco>""",
        [0.2, -0.15, 0.1, -0.05, 0.08, -0.1, 0.12, -0.06, 0.05, 0.07, -0.09],
        [0.6, 0.3],
    ),
    (
        "grid_edge_equality_on_box",
        """<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <geom type="box" size="0.3 0.3 0.1" pos="0 0 -0.1"/>
    <flexcomp name="g" type="grid" count="3 3 1" spacing="0.06 0.06 0.06" pos="0 0 0.015" dim="2" radius="0.01" mass="0.9">
      <contact selfcollide="none"/>
      <edge equality="true"/>
    </flexcomp>
  </worldbody>
</mujoco>""",
        [0.0] * 27,
        [],
    ),
    (
        "grid_edge_equality_on_mesh",
        f"""<mujoco>
  <option timestep="0.002"/>{CUBE_MESH}
  <worldbody>
    <geom type="mesh" mesh="cube" pos="0 0 -0.1"/>
    <flexcomp name="g" type="grid" count="3 3 1" spacing="0.06 0.06 0.06" pos="0 0 0.015" dim="2" radius="0.01" mass="0.9">
      <contact selfcollide="none"/>
      <edge equality="true"/>
    </flexcomp>
  </worldbody>
</mujoco>""",
        [0.0] * 27,
        [],
    ),
    (
        "grid_edge_equality_on_mesh_no_midphase",
        f"""<mujoco>
  <option timestep="0.002"><flag midphase="disable"/></option>{CUBE_MESH}
  <worldbody>
    <geom type="mesh" mesh="cube" pos="0 0 -0.1"/>
    <flexcomp name="g" type="grid" count="3 3 1" spacing="0.06 0.06 0.06" pos="0 0 0.015" dim="2" radius="0.01" mass="0.9">
      <contact selfcollide="none"/>
      <edge equality="true"/>
    </flexcomp>
  </worldbody>
</mujoco>""",
        [0.0] * 27,
        [],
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
    for name, xml, qvel0, ctrl0 in SCENES:
        m = mujoco.MjModel.from_xml_string(xml)
        d = mujoco.MjData(m)
        d.qvel[:] = qvel0
        if ctrl0:
            d.ctrl[:] = ctrl0
        steps = []
        for k in range(1, 21):
            mujoco.mj_step(m, d)
            steps.append({
                "step": k,
                "ncon": int(d.ncon),
                "qpos": hexes(d.qpos),
                "qvel": hexes(d.qvel),
            })
        cases.append({
            "name": name,
            "xml": xml,
            "qvel0": [float(x) for x in qvel0],
            "ctrl0": [float(x) for x in ctrl0],
            "flexedge_length0": hexes(m.flexedge_length0),
            "actuator_lengthrange": [hexes(r) for r in m.actuator_lengthrange],
            "actuator_acc0": hexes(m.actuator_acc0),
            "steps": steps,
        })
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump({"oracle": built, "cases": cases}, f, separators=(",", ":"), sort_keys=True)
        f.write("\n")
    print(f"{len(cases)} cases -> {out_path}")


if __name__ == "__main__":
    main()
