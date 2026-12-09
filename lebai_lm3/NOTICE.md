# Notice: Lebai LM3 package

## What is in this package

- `apps/`, `dora_moveit_package.yaml`, `sim/lm3.sim_joints.yaml`: written for dora-moveit, under the licence of this
  repository (see `LICENSE` in the repository root).
- `arms/lm3.arm.yaml` and `sim/lm3.xml`: the kinematics, the joint limits, the link masses, centres of mass and
  diagonal inertia entries in them are Lebai's numbers, from the `lebai_lm3_support` URDF (below). They are not under this
  repository's licence; they fall under the same upstream licence situation as the meshes (Apache-2.0 at the
  upstream root, BSD in the package's `package.xml`; see below). What in these two files is not from the URDF is
  listed under "Origin of the model and the description".
- `sim/meshes/*.stl` (seven files: `base_link.stl`, `link1.stl` ... `link6.stl`): the LM3's link meshes, from
  Lebai's `lebai_lm3_support` ROS package. They are not original work of this repository.
- `LICENSES/Apache-2.0.txt`: the Apache License 2.0, unmodified (from <https://www.apache.org/licenses/LICENSE-2.0.txt>).
- `LICENSES/BSD-3-Clause.txt`: the standard SPDX BSD-3-Clause text, with the copyright line left as the template's
  `<year> <owner>` placeholder. `package.xml` declares only "BSD", with no variant and no copyright holder. The
  BSD-3-Clause text is shipped as the most common reading of that word, so that recipients have a licence text under
  either reading; the Apache-2.0 text is shipped as well.

## Origin of the meshes

The STL files are byte-for-byte identical (checked by git blob hash, all seven) to
`lebai_lm3_support/meshes/lm3/visual/` at commit `0401a2c6ecb4d86b1e39378c1a28b4e58caa9b8b` ("noetic-dev init",
2021-05-12) of <https://github.com/lebai-robotics/lebai-ros-sdk>. The package's `meshes/lm3/collision/` directory at
that commit holds the same files. The MuJoCo model loads each mesh for both the visual and the collision geometry.

Later commits of that repository carry different mesh bytes (re-exported files); this package does not use them.

## Origin of the model and the description

Compared on 2026-12-04, read-only, with `lebai_lm3_support/urdf/lm3_macro.xacro` at the same commit
`0401a2c6ecb4d86b1e39378c1a28b4e58caa9b8b`
(<https://github.com/lebai-robotics/lebai-ros-sdk/blob/0401a2c6ecb4d86b1e39378c1a28b4e58caa9b8b/lebai_lm3_support/urdf/lm3_macro.xacro>,
SHA-256 `5aa0c23ead2c70cac3a13d4869be4de6e90df1312177a50209bf48a7e9f22c2b`). The comparison was made by reading
the values side by side; they are equal:

- Joint origins: `joint1` z = 0.21583 (`d1`), `joint3` x = -0.28 (`a2`), `joint4` x = -0.26, z = 0.12063 (`a3`,
  `d4`), `joint5` y = -0.09833 (`d5`), `joint6` y = 0.08343 (`d6`); the rotations of 90 degrees about x at `joint2`
  and `joint5` and of -90 degrees at `joint6`. All six axes are z. These are in `arms/lm3.arm.yaml` and in the body
  transforms of `sim/lm3.xml`.
- Limits: -6.28 to 6.28 rad on all six joints, velocity 3.14 rad/s (`arms/lm3.arm.yaml`; the range in `sim/lm3.xml`).
- Inertials of the six links in `sim/lm3.xml`: masses 2.147, 1.972, 1.668, 0.969, 0.969 and 0.584 kg, the centres of
  mass, and the three diagonal inertia entries (`ixx`, `iyy`, `izz`) of each link.

Not in the URDF, or different from it:

- The URDF's inertials also have products of inertia (`ixz`, `iyz`: link 1, 2, 3, 4 and 5); `sim/lm3.xml` has only
  the three diagonal entries (`diaginertia`), so those products are dropped.
- Joint effort limits: the URDF has 100 for joints 1 to 4, 5.5 for joint 5 and 4.6 for joint 6. `sim/lm3.xml`
  has `actuatorfrcrange` 100 for joints 1 to 4, 30 for joint 5 and 20 for joint 6. Their source was not found.
- The position actuators (`kp` 1500 to 2000, `kv` 200 to 300), the world frame, floor, lights and the `tool0`
  marker sphere (the URDF's `tool0` frame is at the flange; the sphere sits 0.08 m beyond it) are not in the URDF.
- `named_poses` (`home`, `safe`), the `home` keyframe, `collision_margin`, the collision spheres in
  `arms/lm3.arm.yaml` and the starting pose were not traced to a public source. They came with the earlier
  integration of this arm that the package was made from, and that integration is not public. No claim is made
  that they are original work of this repository or that they are not; this is for the owner's licence decision.
- The named pose `up` (`[0, -1.5708, 0, -1.5708, 0, 0]`, the arm straight up) was added by this repository on
  2026-12-09; it is the upright pose the UR5e package names `up`, not a number from the URDF or the earlier integration.
- The URDF itself was read as a source of numbers; neither file is a byte copy of it. How the earlier integration
  produced `sim/lm3.xml` from the URDF (by hand or by a converter) is not known.

## Licence of the upstream source (looked up 2026-12-04, read-only)

- The repository has a `LICENSE` file in its root, the Apache License 2.0, with the notice "Copyright [2020] Shanghai
  Lebai Robotics Co., Ltd.": <https://github.com/lebai-robotics/lebai-ros-sdk/blob/0401a2c6ecb4d86b1e39378c1a28b4e58caa9b8b/LICENSE>
  (the same file, blob `81ad285`, is in the repository's current `main`, and GitHub reports the repository as Apache-2.0).
- `lebai_lm3_support/package.xml` at the commit the meshes come from declares `<license>BSD</license>` (author and
  maintainer Liu Fang): <https://github.com/lebai-robotics/lebai-ros-sdk/blob/0401a2c6ecb4d86b1e39378c1a28b4e58caa9b8b/lebai_lm3_support/package.xml>.
  Later versions of the same `package.xml` say `Apache 2.0`.
- There is no separate `LICENSE` file inside `lebai_lm3_support/` at that commit.

The two statements at that commit disagree (Apache-2.0 repository licence, BSD package declaration). Both are
recorded here as evidence; the decision to publish with both on record is the repository owner's. If Apache-2.0
applies, this notice, the licence text (`LICENSES/Apache-2.0.txt`, the unmodified text from apache.org) and an
indication of any change are what its section 4 asks for; the meshes here are unchanged. The licence decision
covers `arms/lm3.arm.yaml` and `sim/lm3.xml` as well as the meshes.
