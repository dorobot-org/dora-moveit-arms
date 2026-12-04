# Notice: UR5e package

## What is in this package

- `arms/ur5e.arm.yaml`, `apps/`, `dora_moveit_package.yaml`: written for dora-moveit, under the licence of this
  repository (see `LICENSE` in the repository root).
- `sim/ur5e.xml`: the UR5e with a Robotiq 2F-85 gripper, a red ball and a place marker, as one MuJoCo model. The arm and
  the gripper parts are derived from MuJoCo Menagerie (below); the rest is written for dora-moveit.
- `sim/ur5e_assets/`: 28 mesh files, 20 `.obj` files of the UR5e and 8 `.stl` files of the Robotiq 2F-85. They are not
  original work of this repository.
- `LICENSES/`: the upstream licence texts that go with the copies (below).

## Origin

Everything below is from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), commit
`526cc497b73413ecd990200b926be9357c6e6b26` (2026-12-03), looked up read-only on 2026-12-04.

| Here | Upstream directory | Licence | Licence file here |
|---|---|---|---|
| `sim/ur5e_assets/*.obj` (20 files: `base_*`, `shoulder_*`, `upperarm_*`, `forearm_*`, `wrist1_*`, `wrist2_*`, `wrist3`); the UR5e part of `sim/ur5e.xml` | [`universal_robots_ur5e/`](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26/universal_robots_ur5e) | BSD-3-Clause, "Copyright 2018 ROS Industrial Consortium" ([`LICENSE`](https://github.com/google-deepmind/mujoco_menagerie/blob/526cc497b73413ecd990200b926be9357c6e6b26/universal_robots_ur5e/LICENSE), blob `f24e07c`) | `LICENSES/mujoco_menagerie-universal_robots_ur5e.LICENSE` |
| `sim/ur5e_assets/*.stl` (8 files: `base_mount`, `base`, `driver`, `coupler`, `follower`, `pad`, `silicone_pad`, `spring_link`); the gripper part of `sim/ur5e.xml` | [`robotiq_2f85/`](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26/robotiq_2f85) | BSD-2-Clause, "Copyright (c) 2013, ROS-Industrial" ([`LICENSE`](https://github.com/google-deepmind/mujoco_menagerie/blob/526cc497b73413ecd990200b926be9357c6e6b26/robotiq_2f85/LICENSE), blob `78c0f73`) | `LICENSES/mujoco_menagerie-robotiq_2f85.LICENSE` |

The two licence files are copied byte for byte from those commits. Both are BSD licences that require the copyright
notice and the licence text to accompany redistributions; the files in `LICENSES/` do that. Each upstream `README.md`
says the model is released under that licence (BSD-3-Clause for the UR5e, BSD-2-Clause for the 2F-85). The Menagerie
repository's root has no single licence; each model directory has its own. GitHub does not report one repository
licence for it.

All 28 mesh files are byte-for-byte identical (checked by git blob hash) to the files in `universal_robots_ur5e/assets/`
and `robotiq_2f85/assets/` at that commit.

## What changed relative to upstream

The meshes are unchanged. `sim/ur5e.xml` joins `universal_robots_ur5e/ur5e.xml` and `robotiq_2f85/2f85.xml` and changes:

- the gripper is mounted on the arm's `attachment_site` (one model instead of two), with the gripper's `2f85` defaults
  and contact exclusions kept;
- the mesh directory is `ur5e_assets` (both upstream directories used `assets`), and the model's name, `<option>`
  (gravity, 1 ms step, `implicitfast`, elliptic cone) and `<visual>`/`<statistic>` settings are set here;
- the arm actuators keep the upstream gains (`gainprm` 2000 / 500, `biasprm` `0 -Kp -Kd`, `forcerange` 150 / 28) but are
  written out one by one as `actuator_<joint>` instead of being taken from the class defaults, and their `ctrlrange`
  is rounded outward by 0.0001 rad (6.2832 instead of 6.2831; 3.1416 instead of 3.1415 for the elbow);
- `fingers_actuator` has `forcerange` of -150 to 150 (upstream: -5 to 5);
- added: a red ball (free body, `red_ball`) and a place marker site (`place_target`), a floor and lights, contact
  exclusions between the ball and the gripper, a `grasp_weld` equality that is inactive, and the spotlight;
- the `home` keyframe includes the ball and the gripper joints;
- comments were edited.
