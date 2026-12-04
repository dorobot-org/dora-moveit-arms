# Notice: SO-101 package

## What is in this package

- `arms/so101.arm.yaml`, `apps/`, `dora_moveit_package.yaml`: written for dora-moveit, under the licence of this
  repository (see `LICENSE` in the repository root). The link geometry of `arms/so101.arm.yaml` (joint origins, axes,
  tool offset) was derived from the MuJoCo model `sim/so101.xml`, i.e. from the upstream model below (README.md has
  the method and the values).
- `sim/so101.xml`: the SO-101 in a pick-and-place scene (a red cube, a place marker, a floor), as one MuJoCo model.
  The robot part is derived from `Simulation/SO101/so101_new_calib.xml` of SO-ARM100 (below); the rest is written for
  dora-moveit.
- `sim/so101_assets/`: 13 `.stl` mesh files of the SO-101. They are not original work of this repository.
- `LICENSES/SO-ARM100.LICENSE`: the upstream licence text that goes with the copies (below).

## Origin

Everything below is from [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), commit
`141aea7bcac2744d92998e30268c413202a56f96` (2026-11-20, the head of `main` when looked up), looked up read-only through
the GitHub API on 2026-12-04.

| Here | Upstream | Licence | Licence file here |
|---|---|---|---|
| `sim/so101_assets/*.stl` (13 files); the robot part of `sim/so101.xml` | [`Simulation/SO101/`](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101): [`so101_new_calib.xml`](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101/so101_new_calib.xml), [`scene.xml`](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101/scene.xml) and `assets/` | Apache License 2.0 ([`LICENSE`](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/LICENSE) in the repository root, blob `261eeb9`) | `LICENSES/SO-ARM100.LICENSE` |

- The licence file is copied byte for byte from that commit (same git blob hash, `261eeb9e9f8b2b4b0d119366dda99c6fd7d35c64`).
  It is the plain Apache License 2.0 text; its appendix's copyright line is the unfilled template
  ("Copyright [yyyy] [name of copyright owner]"). GitHub reports the repository's licence as Apache-2.0.
- There is no `NOTICE` file in the upstream repository's root at that commit, and `Simulation/SO101/` has no licence
  file of its own; the repository's root `LICENSE` covers it.
- `Simulation/SO101/README.md` says the model files were generated with the onshape-to-robot plugin from a CAD model
  in Onshape, and that the motor parameters of the STS3215 servos are adapted from the Open Duck Mini project.
- Apache-2.0 section 4 asks that a redistribution carries the licence text (`LICENSES/`), keeps upstream notices, and
  marks modified files as changed: `sim/so101.xml` says in its header comment that it is derived from
  `so101_new_calib.xml`, and the changes are listed below.

All 13 mesh files are byte-for-byte identical (checked by git blob hash) to the files of the same name in
`Simulation/SO101/assets/` at that commit.

## What changed relative to upstream

The meshes are unchanged. `sim/so101.xml` takes the robot of `so101_new_calib.xml` (bodies, joints, inertials, visual
geometry, the `sts3215` defaults and the six position actuators) and the styling of `scene.xml` (skybox, floor
texture, light), and changes:

- the body chain is the same (same body positions and orientations), with numerical noise of the CAD export rounded
  away (for example `quat="3.56167e-16 1.22818e-15 -1 -4.14635e-16"` written as `quat="0 0 -1 0"`, and
  `5.55112e-17` written as `0`); the joint ranges are written with 5 decimals (for example `-1.91986 1.91986` instead
  of `-1.9198621771937616 1.9198621771937634`);
- the default class is named `so101` (upstream: `so101_new_calib`) and leaves out its `position kp="50"` default (no
  actuator uses it: they all take class `sts3215`); the `backlash` default class is left out; the mesh directory is
  `so101_assets` (upstream: `assets`);
- `<option>` (2 ms step, Newton solver, 50 iterations) is set here; the `<visual>` settings of `scene.xml` are not
  included;
- collision geometry: only the fixed jaw (`wrist_roll_follower_so101_v1`) and the moving jaw keep a collision mesh;
  the other links have visual meshes only;
- the upstream sites `baseframe` and `gripperframe` are not included; a `pinch` site on the `gripper` body (position
  `0.006 -0.000218 -0.085`, approach axis along its local z) is added as the grasp reference;
- added: a red cube (free body, `red_cube`, the model's first joint), a place marker site (`place_target`), a
  `grasp_weld` equality between the gripper and the cube that is inactive, contact exclusions between the cube and the
  gripper bodies, and a `home` keyframe;
- comments were added and edited.
