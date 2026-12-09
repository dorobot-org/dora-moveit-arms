# GEN72 (simulation)

Arm package for the Realman GEN72, a seven-axis arm, in MuJoCo simulation, in the format of dora-moveit's package
manifest 1.1. It has no real-arm driver: the arm adapters are the core's fake arm (`gen72_fake`) and dora-mujoco on
`sim/gen72.xml` (`gen72_sim`).

| What | Where |
|---|---|
| Arm description (joints, limits, named poses `home`, `safe`, `zero`) | `arms/gen72.arm.yaml` |
| MuJoCo model and meshes | `sim/gen72.xml`, `sim/gen72_assets/` |
| Apps | `apps/print_state.py`, `apps/named_poses.py`, `apps/moveit_example.py`, `apps/grasping.py`, `apps/avoidance.py`, `apps/custom_demo.py` |
| Flows | `gen72_fake`, `gen72_sim` (adapter + `named_poses`), `gen72_moveit_example`, `gen72_grasping`, `gen72_avoidance`, `gen72_custom_demo` (`gen72_sim` + the app, planner `ompl`) |
| Licences of the upstream meshes, model and description | `NOTICE.md`, `LICENSES/` |

`apps/named_poses.py` goes to every named pose of the description in order (`home`, `safe`, `zero`), then back to
`home`, and prints `[named_poses] step <n> <pose>: ok, error <e> rad` for each. A move that fails, or ends farther than
`APP_ARRIVAL_TOLERANCE` (default: the contract's arrival tolerance, 0.02 rad) from the pose, prints `FAILED` and exits
with status 1; the last line is `[named_poses] done: 4/4 within <tol> rad` (four moves: three poses and the return
home; `home` and `safe` are the same joint values in this description).

`apps/moveit_example.py` is the MoveGroup example: six moves (the named pose `home`, a joint-space goal, a Cartesian pose
goal, a Cartesian path of 10 cm down and 10 cm sideways, `home` with a box in the planning scene, `home` again). Each
move prints `[moveit_example] step <n> <label>: ok`, or `FAILED (<reason>)` and exits with status 1. For the Cartesian
path, once `execute()` has returned True the app compares the measured joints with the last point of the trajectory and
prints `[moveit_example] cartesian: succeeded, fraction <f>, arrival error <e> rad`; an error above the contract's
arrival tolerance (0.02 rad) is a failure. The app accepts a path that is more than half planned (as the example it
comes from does); the regression requires the whole path. The box of step 5 (`BOX_POSITION`, `BOX_SIZE`) is clear
of `home` and of the joint goal of step 2; `tests/test_avoidance_scene.py` checks that with the collision model of
the arm description. The last line is `Back at home. Example complete!`, and the app then exits.

`apps/grasping.py` is the seven-motion pick and place: `home`, above the object, down to the object, (the gripper
closes: simulated, no motion), up, across to above the target, down to the target, `home`. Each of the seven motions
prints `[grasping] step <n> <label>: ok` (n counts motions, 1 to 7), a failure prints `FAILED (<reason>)` and exits with
status 1; the last line is `Grasping sequence complete.`.

`apps/avoidance.py` adds a box to the planning scene, makes three motions (`home`, a joint-space goal, `home`) and
removes the box; each motion prints `[avoidance] step <n> <label>: ok` (or `FAILED (<reason>)` and exit status 1), and
the last line is `Avoidance demo complete.`. The box (`OBSTACLE_POSITION`, `OBSTACLE_SIZE`) is clear of `home` and of the
goal (`JOINT_GOAL`), but the straight joint-space line between them goes through it, so the `ompl` planner has to
detour; `tests/test_avoidance_scene.py` checks all three facts with the collision model of the arm description. After
motion 2 the app takes the joint states the arm reported during the motion and prints
`[avoidance] min clearance to obstacle_box: <d> m`, the smallest distance from any collision sphere (its radius
counted, the margin not) to the box over those states; `d <= 0` is a failure, and the regression requires `d > 0`.
The distance is taken at the reported states (about every 20 ms), not between them.

With the app variable `APP_PROBE=1` (default `0`; render with `--set APP_PROBE=1`) the second motion is replaced by a
stop / estop / release probe of the arm controller contract: 0.5 s into the motion `stop()`, then `estop()`, a `go()`
that must be refused, `release()` and a `go()` that must succeed. It prints `[APP_PROBE] result {...}` and then
`[APP_PROBE] PASS ...` or `[APP_PROBE] FAIL ...` (exit status 1) with the measured values. PASS needs all of:
`stop()` returned True and the probe's own execution ended as `stopped` or `cancelled` (not `succeeded` or `failed`, which would mean the execution ended for some other reason than the probe's `stop()`); `go_while_estopped` is False;
`displacement_while_estopped` is below `still_position_eps + 0.002` rad (0.004); `release()` returned True;
`go_after_release` is True. The probe's own `go()` calls print `[avoidance] probe ...` lines, not step lines, so there
are three steps either way, and the arm is released at the end.

`apps/custom_demo.py` is a template for your own script. As it stands it connects, prints one line and exits; it does
not move the arm.

## Generate and run

Use dora-cli 1.1.0 and the Python environment of this repository (`requirements.txt` installs the core's commands, `dora-moveit-render` and `dora-moveit-check`).

```bash
dora-moveit-render --package gen72 --workspace build/ws --flow gen72_sim
cd build/ws/flows/gen72_sim
MUJOCO_HEADLESS=1 dora run gen72_sim.gen.yml --stop-after 20s    # leave MUJOCO_HEADLESS out for the viewer
```

`--flow gen72_fake` renders the same dataflow on the fake arm. `build/` is not tracked.

## Check

```bash
dora-moveit-check check --package gen72 --arm gen72 --level 2 --workspace build/ws
```

The repository's tests run the renderer, L0, the model checks and the forward-kinematics comparison for this package
(`pytest`), and L2 (`pytest -m dora`).

## No base spring setting

The model's first joint is `joint1`, an arm joint (there is no free joint), so `gen72_sim` does not set
`DISABLE_BASE_SPRING`. The arm's joints are `qpos[0:7]`, one position actuator each.

## Description and model agree

`tests/test_fk.py` compares the description's forward kinematics with MuJoCo's, in the description's mount frame (the
MuJoCo world, composed with the chain's `mount`, which is the origin here), at zero, at each named pose and at five
random poses inside the limits: the pose of every controlled joint's link agrees to 1e-6 (position and orientation),
all seven joints. The model has no TCP site and the description has no tool offset, so the TCP position is not
compared (that test is skipped). `tests/test_model.py` checks that the joint ranges of the model equal the
description's to 1e-6.

The model is the truth. The description this package started from wrote the quarter turns of its joint origins as
`1.5708` (rounded); the model's body orientations (`quat="0.707105 -0.707108 0 0"` and the like) are a quarter turn,
π/2 + 4.2e-6 rad (5.7e-7 rad more than the rounded `1.5708`). On that description the test failed (the largest orientation difference was 1.2e-6). The link
positions were already equal. No tolerance was widened and the model was not changed.

### What changed

`arms/gen72.arm.yaml`, `origin.rpy` (roll, pitch, yaw, radians) before and after. The new values are the model's
compiled body orientations (`model.body_quat`, normalised by MuJoCo, turned into roll, pitch, yaw in the description's
convention R = Rz(yaw) Ry(pitch) Rx(roll)); each rebuilds the matrix to 1e-11.

| Joint | before | after |
|---|---|---|
| `joint1` | 0, 0, 0 | unchanged |
| `joint2` | -1.5708, 0, 0 | -1.5708005694372709, 0, 0 |
| `joint3` | 1.5708, 0, 0 | 1.5708005694372709, 0, 0 |
| `joint4` | 1.5708, 0, 0 | 1.5708005694372709, 0, 0 |
| `joint5` | -1.5708, 0, 0 | -1.5708005694372709, 0, 0 |
| `joint6` | 1.5708, 0, 0 | 1.5708005694372709, 0, 0 |
| `joint7` | 1.5708, 0, 1.5708 | 1.5708003267948965, 0, 1.5708003267948965 |

`joint7`'s model pitch is -8e-12 and is written as 0. The header comment of the file was rewritten to describe this
file. Nothing else was changed: origins' `xyz`, axes, joint limits, `velocity`, `effort`, `acceleration`, the mount,
the collision spheres and the named poses are as before.

Result of the comparison on the description as it is now: the largest difference over all poses is 3.3e-16 m for link
positions and 8.0e-12 for rotation matrix entries.

## Model

`sim/gen72.xml` is the GEN72 model as it was before it was moved into this package, with two changes, both outside
the kinematics: `meshdir` is `gen72_assets` (the eight loaded meshes are in `sim/gen72_assets/`), and a header
comment was added. Compared with comments removed and `meshdir` ignored, the two files are the same XML.

## Effect of the description change on `moveit_example`

The `origin.rpy` values of joints 2 to 7 changed by about 5.7e-7 rad each (see above). The example's pose goal
(`[0.15, 0.1, 0.6, 0, 0, 0]`) and its two Cartesian steps (the path, 21 waypoints) are the steps that depend on the
description's forward kinematics, so the example was run twice on `gen72_sim`, once on this description and once on a
copy with the old `1.5708` values. The example in this package was used for both runs (the unchanged example in the
core tree was not run with the old description). The printed results are the same: pose goal reached at
`[0.149, 0.100, 0.600]` in both runs, Cartesian path 21 waypoints, 100% achieved, arrival error 0.0001 rad in both. The
largest difference between the two descriptions' forward kinematics at the tip, over the zero pose and the example's
joint goal and the grasping targets, is 2.7e-7 m. No measurable difference.

Since dora-moveit `20c51e6` the example gives the pose goal (`[0.15, 0.1, 0.6]`) and the path's two waypoints as
positions only: the core's IK matches an orientation when one is given, and the GEN72 cannot reach the zero
orientation from these joints (the pose goal failed with `ik_limits`, the path with too many IK failures). The tool
keeps its current orientation; the results are unchanged (see Results).

## Starting pose

`SIM_INITIAL_POSE` is `safe`.

## Licence

The meshes, and the model and the description (conversions of the GEN72 URDF), are from RealManRobot's rm_models
repository (Apache License 2.0 notice at the repository root; the URDF package's `package.xml` says BSD). The Apache
License 2.0 text and the upstream notice are in `LICENSES/`; `NOTICE.md` has the commit, the SHA-256
of each mesh and the links.

## Results

Regression (`pytest -m dora tests/test_regress_gen72.py`; the tests judge the app's own output, since
`dora run --stop-after` exits 0 even when the app failed half way):

| Flow | Expected | This run |
|---|---|---|
| `gen72_sim` | `named_poses`: home, safe, zero, home | exit 0, 4 `ok` steps, `[named_poses] done: 4/4 within 0.02 rad` |
| `gen72_fake` | same | exit 0, 4 `ok` steps, `[named_poses] done: 4/4 within 0.02 rad` |
| `gen72_moveit_example` | `moveit_example`: six moves, the Cartesian path among them | exit 0, 6 `ok` steps, `[moveit_example] cartesian: succeeded, fraction 1.00, arrival error 0.0001 rad`, `Example complete!` |
| `gen72_grasping` | `grasping`: seven motions | exit 0, 7 `ok` steps, `Grasping sequence complete.` |
| `gen72_avoidance` | `avoidance`: three motions, box in the scene | exit 0, 3 `ok` steps, `Avoidance demo complete.` |
| `gen72_avoidance` with `APP_PROBE=1` | same, with the stop / estop / release probe as motion 2 | exit 0, 3 `ok` steps, `[APP_PROBE] PASS` (stop True, final state `stopped`, `go_while_estopped` False, displacement 1.1e-5 rad, release True, `go_after_release` True) |
| `gen72_custom_demo` | `custom_demo`: connects and exits | exit 0, no traceback |

Conformance, `dora-moveit-check check --level 2` with contract defaults and no `--set`, headless, on the dora-moveit
commit named in the repository README's "Core version" section: L1 PASS on `gen72_fake` (the expiry step moves 1.571
rad, then the arm is at rest within 0.14 s; `A9.source_stamps` (contract 1.2) PASS: 1791 `arm_joint_state` and 177
`arm_status` in 8 scenarios, all stamped, `seq` +1, stamps never backwards, one source instance); `level: L2` with all
six L2 checks PASS:

- `L2.boot_still`: moved 0.0000 rad in 3 s with no request
- `L2.reach`: home, safe, zero, the offset pose reached; largest error 0.0010 rad (limit 0.02)
- `L2.stop`: stop during the motion confirmed in 0.04 s, then moved 0.0001 rad
- `L2.estop`: `go()` refused while latched; moved 0.0000 rad (limit 0.0040)
- `L2.release`: `release()` and the `go()` after it both returned True
- `L2.shutdown`: the dataflow exited on SIGINT, exit 0, no traceback

`dora-moveit-check arm-exec --health-ttl-ns 1000000000 --lease-ttl-ns 2000000000` (arm-exec/2 through
`builtin:arm_command` on `gen72_fake`, synthetic TTLs), on the same core: 14 PASS, 1 SKIP (`arm_exec.gripper`: the
adapter declares no gripper); `plan_only` and `move_measured` go to `zero`, and `settle_after_success` gets positive
evidence after the retire's settle stop, with no revoke.
