# Notice: G1 left-arm package

## Upstream model

`sim/g1_source.urdf` is a newline-normalized copy of `robots/g1_description/g1_29dof_rev_1_0.urdf` in
[unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros) at commit
`de7f712acbe0b9dde77ca4e1c35183396c2a9b82` (source Git blob `15b73fca0c1e4f49db23c12b9c703917f1d50f80`).
Its source and licence are BSD 3-Clause, retained in `LICENSES/unitree_ros.LICENSE`.
The vendored newline-normalized URDF SHA-256 is
`f751dbd8a0cdb653dc705cc8aaa36de6658054d0fb98faf18c0462a6707d20e5`; the generator refuses any other source bytes.

`arms/g1.arm.yaml` and `sim/g1.xml` are derived from that source by `sim/generate.py`: only the seven left-arm
joints and rubber hand are dynamic; the base is the shoulder-pitch reference frame, the torso is fixed, mesh
geometry is replaced by primitives, operational velocity/acceleration limits are reduced, and position servos
are added. The original joint transforms, axes, position limits, effort bounds and inertials are retained under
the documented fixed-frame change. These changes do not claim a vendor-validated full-body or hardware model.

The manifest, tests and package-specific apps are under this repository's Apache License 2.0. The named-pose and
state apps adapted from the existing packages retain the core example notice in `LICENSES/dora-moveit-MIT.txt`.
