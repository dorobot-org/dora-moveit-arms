# dora-moveit-arms

Simulation arm packages for [dora-moveit](https://github.com/dora-rs/dora-moveit), in the format of its package
manifest 1.1. Each directory is one package: an arm description, a MuJoCo model, small apps, and the flows that
dora-moveit's renderer turns into dataflows. None of them has a real-arm driver; the arm adapters are the core's fake
arm and dora-mujoco.

## Packages

| Directory | Arm | Flows | L2 | Licence of the upstream files |
|---|---|---|---|---|
| `lebai_lm3/` | Lebai LM3, 6 axes | `lm3_fake`, `lm3_sim`, `lebai_lm3_inspection` | pass | Apache-2.0 repository, BSD package declaration (both recorded, see `NOTICE.md`) |
| `ur5e/` | Universal Robots UR5e, 6 axes, Robotiq 2F-85 in the model | `ur5e_fake`, `ur5e_sim`, `ur5e_moveit_example` | pass | BSD-3-Clause and BSD-2-Clause (MuJoCo Menagerie) |
| `so101/` | SO-101, 5 axes | `so101_fake`, `so101_sim` | pass | Apache-2.0 (SO-ARM100 repository) |
| `gen72/` | Realman GEN72, 7 axes | `gen72_fake`, `gen72_sim`, `gen72_moveit_example`, `gen72_grasping`, `gen72_avoidance`, `gen72_custom_demo` | pass | Apache-2.0 notice at the upstream root, BSD package declaration (see `NOTICE.md`) |

"L2" is level 2 of dora-moveit's conformance check (simulation adapter, the core's backbone, the core's L2 app), run
with the contract defaults. Each package's `dora_moveit_package.yaml` records what was run in its `verified` entry,
and its `README.md` has the numbers. The files written for this repository are licensed under the Apache License 2.0 (`LICENSE`, `NOTICE`); the
example apps adapted from dora-moveit keep its MIT notice (`LICENSES/dora-moveit-MIT.txt`), and each package's
`NOTICE.md` and `LICENSES/` cover the files taken from elsewhere.

## Set up

You need [uv](https://docs.astral.sh/uv/), Python 3.11 and a dora-moveit checkout at the commit named under
[Core version](#core-version).

```bash
git clone https://github.com/dorobot-org/dora-moveit-arms.git
git clone https://github.com/dora-rs/dora-moveit.git
git -C dora-moveit checkout <the commit under Core version>
cd dora-moveit-arms
export DORA_MOVEIT_ROOT=$PWD/../dora-moveit
uv venv --python 3.11 .venv
uv pip install --python .venv/bin/python -e "$DORA_MOVEIT_ROOT/dora_moveit" -e "$DORA_MOVEIT_ROOT/dora-mujoco" -r requirements.txt
export PATH="$PWD/.venv/bin:$PATH"     # the dora in the venv is dora-cli 1.1.0; an older dora on PATH does not work
dora --version
```

If your shell sets `PYTHONPATH` or `AMENT_PREFIX_PATH` (a ROS environment), unset them for these commands; the tests
do that themselves.

## Generate, run, check

Replace `<package>` and `<flow>` with a package directory and one of its flows (table above).

```bash
# generate the dataflow into a workspace
python $DORA_MOVEIT_ROOT/tools/render/render.py --package <package> --workspace build/ws --flow <flow>

# run it; leave MUJOCO_HEADLESS out to open the viewer
cd build/ws/flows/<flow>
MUJOCO_HEADLESS=1 dora run <flow>.gen.yml --stop-after 30s
cd -

# conformance check, level 2
python $DORA_MOVEIT_ROOT/tools/conformance/run.py check --package <package> --arm <arm> --level 2 --workspace build/ws
```

`<arm>` is `lm3`, `ur5e`, `so101` or `gen72`. `build/` is not tracked.

## Tests

```bash
pytest -q            # renderer, L0, model, forward kinematics, hygiene; no dataflows
pytest -m dora -q    # L2 and the regression flows of every package; runs dataflows, takes several minutes
```

The `dora` tests check that the `dora` they use is 1.1.0; the check runs whenever such tests are collected, so
`pytest -q` (which deselects them) also stops if the `dora` in the virtual environment is not 1.1.0. Their time limits are twice the duration measured on a fast
desktop. On a slower machine set `ARMS_TIME_SCALE` (a number of at least 1, default 1) to multiply all of them; CI
uses 3.

## Core version

The tests and the CI workflow use dora-moveit at commit `e7ad6ca4a370c55192c707d18437e843bcfed548`.

The fixes these packages need (the Cartesian-trajectory render fix, the MuJoCo hold after a stop, the capped targets
of the L1 and L2 checks, the velocity-aware step of the expiry check, and the `ompl` planner's collision checking with
the geometry of the arm description; the core's `collision_check_op` now uses the arm description too, and the core
keeps only the reference arm) are merged in
[dora-rs/dora-moveit](https://github.com/dora-rs/dora-moveit), and CI checks out that commit. To run the tests locally,
check out the same commit and point `DORA_MOVEIT_ROOT` at it.

## When an arm gets a real driver

A package here stays a simulation package. When an arm gets a real-arm driver, the whole package moves into the
driver's own `<vendor>-<model>-dora-node` repository, and this repository keeps only a pointer to it.

B601-RS: a real-arm package in its own repository, `dorobot-org/rebot-b601-dora-node`; it will be public once it can be
tested.

## Known limitations

Shutting down a run with the MuJoCo viewer open can end in a segmentation fault of the simulator process. It was
seen in every viewer run tried and in none of the headless runs (`MUJOCO_HEADLESS=1`, as in the tests and CI).

The `ompl` planner checks collisions with the collision spheres of the arm description: against itself and against
the planning scene. It does not know the gripper or tool geometry beyond what the description gives (the GEN72 and
LM3 descriptions have no tool spheres), and it checks each straight joint-space segment of the plan at poses about
0.05 rad apart (joint-space distance), so a thin object can still fall between two checked poses. The GEN72
avoidance example checks that the executed path stays clear of its box; see [`gen72/README.md`](gen72/README.md).
