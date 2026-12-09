# UR5e (simulation)

Arm package for the Universal Robots UR5e, a six-axis arm, in MuJoCo simulation, in the format of dora-moveit's package
manifest 1.1. The model also carries a Robotiq 2F-85 gripper, a red ball on the floor and a place marker. It has no
real-arm driver: the arm adapters are the core's fake arm (`ur5e_fake`) and dora-mujoco on `sim/ur5e.xml`
(`ur5e_sim`).

| What | Where |
|---|---|
| Arm description (joints, limits, tool offset, named poses `home`, `safe`, `zero`, `up`) | `arms/ur5e.arm.yaml` |
| MuJoCo model and meshes | `sim/ur5e.xml`, `sim/ur5e_assets/` |
| Apps | `apps/print_state.py`, `apps/named_poses.py`, `apps/moveit_example.py` |
| Flows | `ur5e_fake`, `ur5e_sim` (adapter + `named_poses`), `ur5e_moveit_example` (`ur5e_sim` + `moveit_example`, planner `ompl`) |
| Licences of the upstream models | `NOTICE.md`, `LICENSES/` |

`apps/named_poses.py` goes to every named pose of the description in order (`home`, `safe`, `zero`, `up`), then back to
`home`, and prints `[named_poses] step <n> <pose>: ok, error <e> rad` for each. A move that fails, or ends farther than
`APP_ARRIVAL_TOLERANCE` (default: the contract's arrival tolerance, 0.02 rad) from the pose, prints `FAILED` and exits
with status 1; the last line is `[named_poses] done: 5/5 within <tol> rad` (five moves: four poses and the return home).

`apps/moveit_example.py` is the MoveGroup example: six moves (the named pose `home`, a joint-space goal, a Cartesian pose
goal, a Cartesian path of 10 cm down and 10 cm sideways, `home` with a box in the planning scene, `home` again). Each
move prints `[moveit_example] step <n> <label>: ok`, or `FAILED (<reason>)` and exits with status 1. For the Cartesian
path, once `execute()` has returned True the app compares the measured joints with the last point of the trajectory and
prints `[moveit_example] cartesian: succeeded, fraction <f>, arrival error <e> rad`; an error above the contract's
arrival tolerance (0.02 rad) is a failure. The box of step 5 (`BOX_POSITION`, `BOX_SIZE`) is clear of the poses the arm is in
before and after that step; `tests/test_ur5e_scene.py` checks that with the collision model of the arm description. The last line is
`Back at home. Example complete!`, and the app then exits.

## Generate and run

Use dora-cli 1.1.0 and the Python environment of this repository (`requirements.txt` installs the core's commands, `dora-moveit-render` and `dora-moveit-check`).

```bash
dora-moveit-render --package ur5e --workspace build/ws --flow ur5e_sim
cd build/ws/flows/ur5e_sim
MUJOCO_HEADLESS=1 dora run ur5e_sim.gen.yml --stop-after 30s    # leave MUJOCO_HEADLESS out for the viewer
```

`--flow ur5e_fake` renders the same dataflow on the fake arm. `build/` is not tracked.

## Check

```bash
dora-moveit-check check --package ur5e --arm ur5e --level 2 --workspace build/ws
```

The repository's tests run the renderer, L0, the model checks and the forward-kinematics comparison for this package
(`pytest`), and L2 (`pytest -m dora`).

## The base spring is off

`ur5e_sim` sets `DISABLE_BASE_SPRING: "1"`. The first joint of the model is the free ball (`ball_joint`), not an arm
joint, and dora-mujoco otherwise adds a base spring (meant for mobile bases) to a free first joint, which has no use
here. The arm's joints are found in the model by name.

## Description and model agree

`tests/test_fk.py` compares the description's forward kinematics with MuJoCo's, in the description's mount frame (the
MuJoCo world, composed with the chain's `mount`, which is the origin here), at zero, at each named pose and at five
random poses inside the limits: the pose of every controlled joint's link agrees to 1e-6 (position and orientation),
all six joints, and the TCP position agrees with the model's `ee_site` to 1e-6. `tests/test_model.py` checks that the
joint ranges of the model equal the description's to 1e-6. (The model's `home` keyframe is not checked against the
description; only the LM3 package has that test.)

The model is the truth. To make the two agree, `arms/ur5e.arm.yaml` was changed from the description it started as:

| Where | Before | After | Why |
|---|---|---|---|
| `lower` / `upper` of `shoulder_pan_joint`, `shoulder_lift_joint`, `wrist_1_joint`, `wrist_2_joint`, `wrist_3_joint` | -6.2832 / 6.2832 | -6.28319 / 6.28319 | the model's range is 6.28319 (`range="-6.28319 6.28319"`) |
| `lower` / `upper` of `elbow_joint` | -3.1416 / 3.1416 | -3.1415 / 3.1415 | the model's range is 3.1415 |
| header comment | named the config class it was generated from | describes this file | the config class is not part of this package |

Nothing else was changed (the origins, `velocity`, `effort`, `acceleration`, the tool offset and the named poses
are as before). No tolerance was widened and no joint needs a `frame_offsets` entry.

The description's frame is the MuJoCo world: the first joint's origin yaw of pi matches the model's `base` body
(`quat="0 0 0 -1"`) at the world origin, and is unchanged.

The TCP: the description's tool offset (`tool`, 0.2558 m along y of the last link) puts the TCP at the model's
`ee_site` position; the test compares positions only. The orientation of `ee_site` differs from the description's tool
frame by 120 degrees. This is a difference in how the two define the tool frame (the description's tool is a translation
only and has no orientation), not an error, and the test does not compare it. The last link's orientation is compared
on its own, with the joint poses above.

## Starting pose

`SIM_INITIAL_POSE` is `safe`, as in the original example.

## Licence

The meshes and the arm and gripper parts of the model are from MuJoCo Menagerie (`universal_robots_ur5e`, BSD-3-Clause;
`robotiq_2f85`, BSD-2-Clause). The licence texts are in `LICENSES/`; `NOTICE.md` has the commit, the links and what was
changed.

## Results

Regression (`pytest -m dora tests/test_regress_ur5e.py`; the tests judge the app's own output, since
`dora run --stop-after` exits 0 even when the app failed half way):

| Flow | Expected | This run |
|---|---|---|
| `ur5e_sim` | `named_poses`: home, safe, zero, up, home | exit 0, 5 `ok` steps, `[named_poses] done: 5/5 within 0.02 rad` |
| `ur5e_fake` | same | exit 0, 5 `ok` steps, `[named_poses] done: 5/5 within 0.02 rad` |
| `ur5e_moveit_example` | `moveit_example`: six moves, the Cartesian path among them | exit 0, 6 `ok` steps, `[moveit_example] cartesian: succeeded, fraction 1.00, arrival error 0.0044 rad`, `Example complete!` |

Conformance, `dora-moveit-check check --level 2` with contract defaults and no `--set`, headless, on the dora-moveit
commit named in the repository README's "Core version" section: L1 PASS on `ur5e_fake` (the expiry step moves 1.256 rad,
then the arm is at rest within 0.14 s; `A9.source_stamps` (contract 1.2) PASS: 1819 `arm_joint_state` and 178
`arm_status` in 8 scenarios, all stamped, `seq` +1, stamps never backwards, one source instance); `level: L2` with all
six L2 checks PASS:

- `L2.boot_still`: moved 0.0000 rad in 3 s with no request
- `L2.reach`: home, safe, zero, up, the offset pose reached; largest error 0.0046 rad (limit 0.02)
- `L2.stop`: stop during the motion confirmed in 0.04 s, then moved 0.0000 rad
- `L2.estop`: `go()` refused while latched; moved 0.0000 rad (limit 0.0040)
- `L2.release`: `release()` and the `go()` after it both returned True
- `L2.shutdown`: the dataflow exited on SIGINT, exit 0, no traceback

`dora-moveit-check arm-exec --health-ttl-ns 1000000000 --lease-ttl-ns 2000000000` (arm-exec/2 through
`builtin:arm_command` on `ur5e_fake`, synthetic TTLs), on the same core: 14 PASS, 1 SKIP (`arm_exec.gripper`: the
adapter declares no gripper); `plan_only` and `move_measured` go to `safe`, and `settle_after_success` gets positive
evidence after the retire's settle stop, with no revoke.
