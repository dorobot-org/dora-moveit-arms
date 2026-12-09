# Lebai LM3 (simulation)

Arm package for the Lebai LM3, a six-axis arm, in MuJoCo simulation, in the format of dora-moveit's package manifest
1.1. It has no real-arm driver: the arm adapters are the core's fake arm (`lm3_fake`) and dora-mujoco on
`sim/lm3.xml` (`lm3_sim`).

| What | Where |
|---|---|
| Arm description (joints, limits, named poses `home`, `safe`, `up`) | `arms/lm3.arm.yaml` |
| MuJoCo model, meshes, joint-name map | `sim/lm3.xml`, `sim/meshes/`, `sim/lm3.sim_joints.yaml` |
| Apps | `apps/print_state.py`, `apps/named_poses.py`, `apps/inspection.py` |
| Flows | `lm3_fake`, `lm3_sim` (adapter + `named_poses`), `lebai_lm3_inspection` (`lm3_sim` + `inspection`, OMPL planner) |

`apps/named_poses.py` goes to every named pose of the description in order (`home`, `safe`, `up`), then back to `home`, and
prints `[named_poses] step <n> <pose>: ok, error <e> rad` for each. A move that fails, or ends farther than
`APP_ARRIVAL_TOLERANCE` (default: the contract's arrival tolerance, 0.02 rad) from the pose, prints `FAILED` and exits with status 1; the last line is
`[named_poses] done: <n>/<n> within <tol> rad`. `home` and `safe` are the same pose in the description; `up` (the arm
straight up, `[0, -1.5708, 0, -1.5708, 0, 0]`, the upright pose the UR5e package also names) is a pose away from them:
the arm-exec conformance suite's plan-only and move steps go to the named pose farthest from where the arm is, and with
only `home` and `safe` there was nothing to plan. `up` is a singular pose (the elbow straight, joints 4 and 6
aligned): it is a joint-space target, and a Cartesian or relative move from it can be refused (`ik_no_solution`,
`joint_jump`); go `home` first.

`apps/inspection.py` goes to three inspection viewpoints (inverse kinematics, then a planned move) and back to home, four
moves, printing `[inspection] step <n> <label>: ok` after each and `[inspection] Inspection complete. Returned home.`
at the end; a failure prints `FAILED (<reason>)` and exits with status 1. With the default variables
(`CAPTURE_CAMERA_INDEX` and `CAPTURE_OUTPUT_DIR` empty) it opens no camera and does not import OpenCV; set
`CAPTURE_CAMERA_INDEX` (and OpenCV in the environment) to save a picture at each viewpoint, into `CAPTURE_OUTPUT_DIR`
or `result_captures`.

## Generate and run

Use dora-cli 1.1.0 and the Python environment of this repository (`requirements.txt` installs the core's commands, `dora-moveit-render` and `dora-moveit-check`).

```bash
dora-moveit-render --package lebai_lm3 --workspace build/ws --flow lm3_sim
cd build/ws/flows/lm3_sim
MUJOCO_HEADLESS=1 dora run lm3_sim.gen.yml --stop-after 30s    # leave MUJOCO_HEADLESS out for the viewer
```

`--flow lm3_fake` renders the same dataflow on the fake arm. `build/` is not tracked.

## Check

```bash
dora-moveit-check check --package lebai_lm3 --arm lm3 --level 2 --workspace build/ws
```

The repository's tests run the renderer, L0, the model checks and the forward-kinematics comparison for this package
(`pytest`), and L2 (`pytest -m dora`).

## Description and model agree

`tests/test_fk.py` compares the description's forward kinematics with MuJoCo's, in the description's mount frame (the
MuJoCo world, composed with the chain's `mount`, which is the origin here), at zero, at each named pose and at five random poses inside the limits: the
pose of every controlled joint's link agrees to 1e-6 (position and orientation), all six joints. The model has no
TCP site, so the TCP position is not compared (`tcp_site` is `None`). `tests/test_model.py` checks that the joint
ranges of the model equal the description's to 1e-6 and that the model's `home` keyframe equals the description's
`home`.

## Starting pose

`SIM_INITIAL_POSE` is `safe`, as in the original example (`safe` equals `home` for this arm).

## Licence

The meshes, and the numbers in the arm description and the model (joint origins, limits, masses, centres of mass and
diagonal inertia entries), are from Lebai's `lebai_lm3_support` ROS package. The upstream repository is Apache-2.0 while the
package manifest at the commit they come from says BSD; both are recorded in `NOTICE.md`, together with what in the
description and the model could not be traced. The Apache License 2.0 text is in
`LICENSES/Apache-2.0.txt`; the BSD-3-Clause text is in `LICENSES/BSD-3-Clause.txt`.

## Results

Regression results (`pytest -m dora tests/test_regress_lebai_lm3.py`; the tests judge the app's own output, since
`dora run --stop-after` exits 0 even when the app failed half way):

| Flow | Baseline | This run |
|---|---|---|
| `lebai_lm3_inspection` | 4 trajectories (3 viewpoints and home) | exit 0, 4 `ok` steps, 0 `FAILED`, `Inspection complete. Returned home.`, no `not_arrived`, no traceback |
| `lm3_sim` | `named_poses`: home, safe, up, home | exit 0, 4 `ok` steps, `[named_poses] done: 4/4 within 0.02 rad` |
| `lm3_fake` | same | exit 0, 4 `ok` steps, `[named_poses] done: 4/4 within 0.02 rad` |

Conformance, `dora-moveit-check check --level 2` with contract defaults and no `--set`, headless, on the dora-moveit
commit named in the repository README's "Core version" section: L1 PASS on `lm3_fake` (the expiry step moves 1.258 rad,
then the arm is at rest within 0.14 s; `A9.source_stamps` (contract 1.2) PASS: 1943 `arm_joint_state` and 191
`arm_status` in 8 scenarios, all stamped, `seq` +1, stamps never backwards, one source instance); `level: L2` with all
six L2 checks PASS:

- `L2.boot_still`: moved 0.0000 rad in 3 s with no request
- `L2.reach`: home, safe, up, the offset pose reached; largest error 0.0033 rad (limit 0.02)
- `L2.stop`: stop during the motion confirmed in 0.04 s, then moved 0.0000 rad
- `L2.estop`: `go()` refused while latched; moved 0.0000 rad (limit 0.0040)
- `L2.release`: `release()` and the `go()` after it both returned True
- `L2.shutdown`: the dataflow exited on SIGINT, exit 0, no traceback

`dora-moveit-check arm-exec --health-ttl-ns 1000000000 --lease-ttl-ns 2000000000` (arm-exec/2 through
`builtin:arm_command` on `lm3_fake`, synthetic TTLs), on the same core: 14 PASS, 1 SKIP (`arm_exec.gripper`: the adapter
declares no gripper); `plan_only` and `move_measured` go to `up` (with only `home` and `safe`, the same pose, there was
nothing to plan: `plan_only` FAILed before `up` was named), and `settle_after_success` gets positive evidence after the
retire's settle stop, with no revoke.
