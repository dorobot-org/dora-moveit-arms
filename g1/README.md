# G1 29DoF left arm (simulation)

Simulation package for the seven-joint left arm of Unitree G1 29DoF, using package manifest 1.1 and the pinned
dora-moveit core. It has no real-arm driver. `g1_fake` uses the core's reference arm; `g1_sim` uses dora-mujoco.

| What | Where |
|---|---|
| Seven-joint description, limits and five distinct named poses | `arms/g1.arm.yaml` |
| Fixed upper-body MuJoCo model and its pinned source | `sim/g1.xml`, `sim/g1_source.urdf` |
| Reproducible model conversion | `sim/generate.py` |
| Apps | `apps/print_state.py`, `apps/named_poses.py`, `apps/acceptance.py` |
| Flows | `g1_fake`, `g1_sim`, `g1_acceptance` |
| Source and licence | `NOTICE.md`, `LICENSES/` |

## Generate and run

Use the repository's Python environment and dora-cli 1.1.0.

```bash
dora-moveit-render --package g1 --workspace build/ws --flow g1_sim
cd build/ws/flows/g1_sim
MUJOCO_HEADLESS=1 dora run g1_sim.gen.yml --stop-after 30s
```

Use `g1_fake` for the same app without physics. Leave `MUJOCO_HEADLESS` out for the viewer.

## P-02.2 acceptance

The acceptance app moves to five **different** targets: `home`, `safe`, `forward` in joint space, then the
`outward` and `raised` TCP positions through the actual IK node. Position-only IK keeps the tool's current
orientation and uses the preceding measured state as its seed. It does not replace that state with a named
joint vector between Cartesian goals. Each target is preconfirmed by collision checking and a non-executing
plan, then must show its own request ID, running execution, successful completion and a fresh measured arrival.
The two position goals additionally require the native IK request, successful status and solution. Arrival is
decoded from that exact raw controller-contract packet, including chain names and velocity fields, and is
checked again when replaying the evidence.

Two fixed inner-body keepout boxes represent a torso core and the stationary right-shoulder region. They are
coarse fixtures in the shoulder frame, not a complete humanoid collision model. A separate box is placed at a
reachable goal for the collision negative: the start must stay clear, the planner must specifically refuse the
goal, and no trajectory/execution of that request may appear. The app removes the box and confirms planning
recovers. The limit negative submits a finite value 0.05 rad beyond the first joint's upper limit and requires
an explicit limits refusal without sending a new request or moving the arm. Both negatives require at least
0.3 s of fresh valid feedback with no gap above 0.1 s, no Dora STOP and peak joint displacement below 0.004 rad;
comparing two cached endpoint readings is insufficient.

```bash
# From the repository root; choose a fresh evidence destination.
export P02_EVIDENCE_DIR="$(pwd)/build/evidence/P-02.2"
dora-moveit-render --package g1 --workspace build/ws --flow g1_acceptance \
  --set APP_EVIDENCE_DIR="$P02_EVIDENCE_DIR"
cd build/ws/flows/g1_acceptance
MUJOCO_HEADLESS=1 dora run g1_acceptance.gen.yml --stop-after 30s
```

To archive directly for the parent task, set `P02_EVIDENCE_DIR` to its actual `pilot-1/tests/P-02.2` directory
before rendering. Each run creates a unique subdirectory containing `manifest.json`, `inputs/`, `events.jsonl`,
`joint_states.jsonl` and `summary.json`. Renderer metadata and the actual generated graph are archived in
`inputs/`; the app verifies the adapter is `g1_sim`/MuJoCo before assigning the simulation scope. Rendering it
with `g1_fake` is refused. The directory is printed at the end. Require `summary.json` to have
`complete: true`, `passed: true`, five successes and two rejections, and require the app marker:

```text
[g1_acceptance] PASS: 5/5 goals, 2/2 rejections
```

`dora run --stop-after` alone is insufficient evidence: it can outlive an app failure. Original native reasons
and request/execution IDs remain in JSONL, including the collision and limits refusal records. No hardware
validation scope is accepted by this simulation app.

The pinned core's `PlanningSceneInterface.remove_world_object` uses an inconsistent field name. This app sends
the existing `scene_command` protocol's `{action: remove, name: ...}` through the same scene interface and checks
the acknowledgement and subsequent planning recovery. The dependency pin is unchanged.

## Check

```bash
dora-moveit-check check --package g1 --arm g1 --level 2 --workspace build/ws
python g1/sim/generate.py --check
```

The shared model, FK, collision and package tests include G1. Dataflow results must be checked from the app's
completion marker and measured arrival, as well as the process exit status.

## Frames and model scope

The description's world frame is the left shoulder-pitch joint frame **before joint rotation**. Its fixed pose in
the official torso frame is xyz `[0.0039563, 0.10022, 0.24778]` m and rpy
`[0.27931, 0.000054949, -0.00019159]` rad. All app Cartesian goals are in that shoulder frame.
The TCP is the rubber-hand mounting point: xyz `[0.0415, 0.003, 0]` m in the wrist-yaw link.

The simulator fixes the torso and includes only seven active left-arm joints. It is an independent arm simulation,
not a walking or balance simulation of the complete humanoid. The joint origins, axes, limits and arm/hand inertials
come from the pinned official source. Primitive visual geometry replaces meshes; the core uses the description's
sphere strings for planning collisions. MuJoCo contact geometry is disabled; collision avoidance is performed by
the core's planning scene and collision model. The operational velocity limit is deliberately reduced to
0.5 rad/s, with 1 rad/s² acceleration; source-rated limits remain in the URDF. Initial pose is `safe`.

Rebuild both generated files with `python g1/sim/generate.py`. The FK tests compare every joint frame and the TCP
against MuJoCo without widening the shared tolerances.

## Real hardware boundary

This repository contains simulation packages. Per its existing policy, when a G1 driver is available the whole G1
package moves to a dedicated robot-node repository, with a pointer retained here. Real acceptance additionally
requires a matching hardware model/mode, measured SDK2 feedback and a real adapter conforming to the core's arm
controller contract. A simulation result is not a hardware result.

## Results

Verified on 2026-12-07 against core `20c51e68f89b29a6400ee54535d83215085813ad`, from an uncommitted working-tree snapshot:
L0 and fake-arm L1 passed; all six MuJoCo L2 checks passed. `package_commit` remains null until a review commit
is assigned. These are simulation results; no hardware run is claimed.

| L2 check | Observed result |
|---|---|
| boot still | 0.0000 rad motion during 2.99 s |
| reach | five named poses and an offset reached, largest error below 0.0001 rad |
| stop | confirmed in 0.03 s; then 0.0000 rad motion over 0.49 s |
| estop | goal refused while latched; 0.0000 rad motion |
| release | release and the following goal both succeeded |
| shutdown | SIGINT shutdown, exit 0, no traceback |

This run used Zenoh's documented TCP-only configuration because the execution sandbox disallows POSIX shared
memory. A normal terminal may use the default transport. The P-02.2 application additionally requires its own
five-goal and two-negative result; L2 alone is not that acceptance report.

The acceptance regression is `pytest -m dora tests/test_regress_g1.py -q`; plain evidence-integrity checks are in
`tests/test_g1_acceptance.py`. Detailed task mapping and the real-hardware deployment boundary are in
[`docs/P-02.2-g1-left-arm.md`](../docs/P-02.2-g1-left-arm.md).

The 2026-12-07 macOS simulation acceptance passed on that core: five distinct goals (three joint and two native IK goals), plus collision and limits refusals with continuous measured no-motion evidence. The repository plain suite passed 139 tests (2 skipped), and the G1 Dora suite passed 5 tests, including explicit rejection of a fake adapter as simulation. Evidence run: `20261207T100049Z-8e7ee66a`, archived under `pilot-1/tests/P-02.2/`.

On 2026-12-08, G1 also reached L0/L1/L2 (all six L2 checks PASS) on `tdpi` / Ascend 310B1,
openEuler 24.03-LTS, aarch64, using core `aaa8af1042008908ca342a4d3daf069e1e9f50fd` and Dora 1.1.0.
The board's P-02.2 application result is archived separately in the acceptance pack; conformance levels alone
do not establish its five-positive/two-negative result. Board execution uses MuJoCo and remains `sim`.
