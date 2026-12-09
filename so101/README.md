# SO-101 (simulation)

Arm package for the SO-101, a five-axis arm with a one-jaw gripper from TheRobotStudio's SO-ARM100 project, in MuJoCo
simulation, in the format of dora-moveit's package manifest 1.1. The model also carries a red cube on the floor and a
place marker. It has no real-arm driver: the arm adapters are the core's fake arm (`so101_fake`) and dora-mujoco on
`sim/so101.xml` (`so101_sim`).

| What | Where |
|---|---|
| Arm description (joints, limits, tool offset, named poses `home`, `safe`, `zero`, `up`) | `arms/so101.arm.yaml` |
| MuJoCo model and meshes | `sim/so101.xml`, `sim/so101_assets/` |
| Apps | `apps/print_state.py`, `apps/named_poses.py` |
| Flows | `so101_fake`, `so101_sim` (adapter + `named_poses`) |
| Licence of the upstream model | `NOTICE.md`, `LICENSES/` |

The description's chain is the five arm joints (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`,
`wrist_roll`). The gripper joint of the model is not part of it.

`apps/named_poses.py` goes to every named pose of the description in order (`home`, `safe`, `zero`, `up`), then back to
`home`, and prints `[named_poses] step <n> <pose>: ok, error <e> rad` for each. A move that fails, or ends farther than
`APP_ARRIVAL_TOLERANCE` (default: the contract's arrival tolerance, 0.02 rad) from the pose, prints `FAILED` and exits
with status 1; the last line is `[named_poses] done: 5/5 within <tol> rad` (five moves: four poses and the return home).

## Generate and run

Use dora-cli 1.1.0 and the Python environment of this repository (`requirements.txt` installs the core's commands, `dora-moveit-render` and `dora-moveit-check`).

```bash
dora-moveit-render --package so101 --workspace build/ws --flow so101_sim
cd build/ws/flows/so101_sim
MUJOCO_HEADLESS=1 dora run so101_sim.gen.yml --stop-after 20s    # leave MUJOCO_HEADLESS out for the viewer
```

`--flow so101_fake` renders the same dataflow on the fake arm. `build/` is not tracked.

## Check

```bash
dora-moveit-check check --package so101 --arm so101 --level 2 --workspace build/ws
```

The repository's tests run the renderer, L0, the model checks and the forward-kinematics comparison for this package
(`pytest`), and L2 (`pytest -m dora`).

## The base spring is off

`so101_sim` sets `DISABLE_BASE_SPRING: "1"`. The first joint of the model is the free cube (`cube_joint`, `qpos[0:7]`),
not an arm joint, and dora-mujoco otherwise adds a base spring (meant for mobile bases) to a free first joint, which
has no use here. The arm's joints are found in the model by name (`qpos[7:12]`).

## Description and model agree

`tests/test_fk.py` compares the description's forward kinematics with MuJoCo's, in the description's mount frame (the
MuJoCo world, composed with the chain's `mount`, which is the origin here), at zero, at each named pose and at five
random poses inside the limits: the pose of every controlled joint's link agrees to 1e-6 (position and orientation),
all five joints, and the TCP position agrees with the model's `pinch` site to 1e-6. `tests/test_model.py` checks that
the joint ranges of the model equal the description's to 1e-6.

The model is the truth. The description this package started from had placeholder link geometry (each joint a plain
offset along z, axes along y or x); the joint ranges already matched the model. On that geometry the test failed:
`shoulder_pan`'s link was 0.0388 m off at zero, and the TCP 0.158 m off the `pinch` site.

### How the geometry was derived

In `sim/so101.xml` each arm joint sits in its own body, and each of those bodies is a direct child of the body of the
joint before it (`base` -> `shoulder` -> `upper_arm` -> `lower_arm` -> `wrist` -> `gripper`). The `base` body is at
the world origin with no rotation, which is the description's mount. Every joint is at its body's origin (no `pos` on
the joint) and turns about the body's z axis (`axis="0 0 1"`). So the description's link frames can be the model's
body frames exactly:

- `origin.xyz` of a joint = the `pos` of its body (in the parent body);
- `origin.rpy` of a joint = the `quat` of its body, as roll, pitch, yaw in the description's convention
  (R = Rz(yaw) Ry(pitch) Rx(roll)). The quaternions were taken from the compiled model (`model.body_quat`, which
  MuJoCo normalises), turned into a matrix with `mju_quat2Mat` and into roll, pitch, yaw; each result rebuilds the
  matrix to 1e-15. `shoulder_lift`'s pitch is -pi/2 (gimbal lock): its roll is set to 0 and the yaw solved for.
  `shoulder_pan`'s `quat="0 0 -1 0"` is a half turn about y, written as pitch pi;
- `axis` = `0 0 1` for every joint;
- `tool.xyz` = the position of the `pinch` site in the `gripper` body (the body of `wrist_roll`).

With these values no joint needs a `frame_offsets` entry in the test, and no tolerance was widened. The largest
differences the test sees are 1.5e-16 m (link positions), 1.0e-15 (rotation matrix entries) and 1.7e-16 m (TCP).

### What changed

`arms/so101.arm.yaml` before and after (pi/2 = 1.5707963267948966, pi = 3.141592653589793 in the file):

| Joint | `origin.xyz` before | after | `origin.rpy` before | after | `axis` before | after |
|---|---|---|---|---|---|---|
| `shoulder_pan` | 0, 0, 0.054 | 0.0388353, -8.97657e-09, 0.0624 | 0, 0, 0 | 0, pi, 0 | 0, 0, 1 | 0, 0, 1 |
| `shoulder_lift` | 0, 0, 0.028 | -0.0303992, -0.0182778, -0.0542 | 0, 1.5708, 0 | 0, -pi/2, -pi/2 | 0, 1, 0 | 0, 0, 1 |
| `elbow_flex` | 0, 0, 0.11 | -0.11257, -0.028, 0 | 0, 0, 0 | 0, 0, pi/2 | 0, 1, 0 | 0, 0, 1 |
| `wrist_flex` | 0, 0, 0.1 | -0.1349, 0.0052, 0 | 0, 0, 0 | 0, 0, -pi/2 | 0, 1, 0 | 0, 0, 1 |
| `wrist_roll` | 0, 0, 0.07 | 0, -0.0611, 0.0181 | 0, 0, 0 | pi/2, 0.04867951485346193, pi | 1, 0, 0 | 0, 0, 1 |

| Where | Before | After |
|---|---|---|
| `tool.xyz` | 0, 0, 0.09 | 0.006, -0.000218, -0.085 (the `pinch` site) |
| header comment | named the config class it was generated from | describes this file |

The `wrist_roll` pitch of 0.0487 rad (2.8 degrees) comes from the `gripper` body's
`quat="0.0172091 -0.0172091 0.706897 0.706897"` of the upstream model; it is kept as it is.

Nothing else was changed: the joint limits, `velocity`, `effort`, `acceleration`, the mount and the named poses are as
before (the collision spheres: see below). Joint values mean the same in both: zero is the model's zero.

The collision sphere radii were reduced (base 0.05 to 0.025, link1 0.045 to 0.0225, link2 0.04 to 0.02, link3
0.035 to 0.0175, link4 0.03 to 0.015 m; the links and their order are unchanged), because the original ones were
far wider than this small arm: with the `ompl` planner's collision checking on, its own named poses collided
(base against link2) and only about 5 % of random poses were free. The links are about 4 cm wide (servo size), so the
new radius plus the description's `collision_margin` of 0.01 m covers a link's half-width. The spheres form strings along the
links (out to the tool point), so they are still a coarse model of the arm's shape. `tests/test_collision_model.py` checks that
every named pose is free of collisions and that more than 20 % of random poses are.

The TCP: the test compares the `pinch` site's position only. The site carries its own rotation (its local z is the
jaw's approach axis); the description's tool is a translation only and has no orientation, so the site's orientation
is not compared. The last link's orientation is compared on its own, with the joint poses above.

The model's `home` keyframe (arm `0 -1 1 0.8 0`, gripper open) is not the description's `home` (`0 -1 1 0 0`) and is
left as it is: dora-mujoco starts the arm at `SIM_INITIAL_POSE`, which overrides the keyframe's arm joints, so the
keyframe only matters when the model is opened on its own.

## Starting pose

`SIM_INITIAL_POSE` is `safe`.

## Licence

The meshes and the robot part of the model are from TheRobotStudio's SO-ARM100 repository
(`Simulation/SO101/so101_new_calib.xml`), Apache License 2.0. The licence text is in `LICENSES/`; `NOTICE.md` has the
commit, the links and what was changed.

## Results

Regression (`pytest -m dora tests/test_regress_so101.py`; the tests judge the app's own output, since
`dora run --stop-after` exits 0 even when the app failed half way):

| Flow | Expected | This run |
|---|---|---|
| `so101_sim` | `named_poses`: home, safe, zero, up, home | exit 0, 5 `ok` steps, `[named_poses] done: 5/5 within 0.02 rad` |
| `so101_fake` | same | exit 0, 5 `ok` steps, `[named_poses] done: 5/5 within 0.02 rad` |

Conformance, `dora-moveit-check check --level 2` with contract defaults and no `--set`, headless, on the dora-moveit
commit named in the repository README's "Core version" section: L1 PASS on `so101_fake` (the expiry step moves 1.198
rad, then the arm is at rest within 0.14 s; `A9.source_stamps` (contract 1.2) PASS: 1780 `arm_joint_state` and 176
`arm_status` in 8 scenarios, all stamped, `seq` +1, stamps never backwards, one source instance); `level: L2` with all
six L2 checks PASS:

- `L2.boot_still`: moved 0.0000 rad in 3 s with no request
- `L2.reach`: home, safe, zero, up, the offset pose reached; largest error 0.0000 rad (limit 0.02)
- `L2.stop`: stop during the motion confirmed in 0.03 s, then moved 0.0001 rad
- `L2.estop`: `go()` refused while latched; moved 0.0000 rad (limit 0.0040)
- `L2.release`: `release()` and the `go()` after it both returned True
- `L2.shutdown`: the dataflow exited on SIGINT, exit 0, no traceback

`dora-moveit-check arm-exec --health-ttl-ns 1000000000 --lease-ttl-ns 2000000000` (arm-exec/2 through
`builtin:arm_command` on `so101_fake`, synthetic TTLs), on the same core: 14 PASS, 1 SKIP (`arm_exec.gripper`: the
adapter declares no gripper); `plan_only` and `move_measured` go to `zero`, and `settle_after_success` gets positive
evidence after the retire's settle stop, with no revoke.
