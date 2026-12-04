# Notice: GEN72 package

## What is in this package

- `dora_moveit_package.yaml`, `apps/`: written for dora-moveit, under the licence of this repository (see `LICENSE`
  in the repository root).
- `arms/gen72.arm.yaml` and `sim/gen72.xml`: conversions of the RealMan GEN72 URDF (below): the joint origins, limits
  and the inertials come from it. They are not under this repository's licence; they fall under the same upstream
  licence situation as the meshes (Apache-2.0 at the upstream root, BSD in the URDF package's `package.xml`; see
  below). Changes against the URDF are listed in `README.md`.
- `sim/gen72_assets/`: eight `.STL` mesh files of the GEN72 (`base_link.STL`, `Link1.STL` ... `Link7.STL`). They are
  not original work of this repository.
- `LICENSES/Apache-2.0.txt`: the Apache License 2.0, unmodified (from <https://www.apache.org/licenses/LICENSE-2.0.txt>).
- `LICENSES/rm_models.LICENSE`: the upstream repository's own root `LICENSE` file (the short notice, below), kept as
  it is.
- `LICENSES/BSD-3-Clause.txt`: the standard SPDX BSD-3-Clause text, with the copyright line left as the template's
  `<year> <owner>` placeholder. `package.xml` declares only "BSD", with no variant and no copyright holder. The
  BSD-3-Clause text is shipped as the most common reading of that word, so that recipients have a licence text under
  either reading; the Apache-2.0 text is shipped as well.

## Origin of the meshes

The eight STL files are byte-for-byte identical (compared by SHA-256 with the files downloaded from the commit below)
to `GEN72/urdf/gen_72_b_description/meshes/` of
[RealManRobot/rm_models](https://github.com/RealManRobot/rm_models) at commit
`cff49bb40f5ed0728505c03bff0e521a0dc21acd`, looked up read-only on 2026-12-04:

| File | SHA-256 |
|---|---|
| `base_link.STL` | `b15ca294840bea449437db83e6f38c62630af02b9b67657a482e8252cc5a6c68` |
| `Link1.STL` | `5bab0c08c6c84eea9af03709c43c470ef9ab2f4f6acd8037e9915a56d8528403` |
| `Link2.STL` | `595a0156d83885ff721cc0a70fff2a2134aaa3ca683e4fd34617528ba1c25b29` |
| `Link3.STL` | `f9c1e9896fa024a3efc340fa2b0140e8bace0bf08483b4daa2f38c10b4a20ee6` |
| `Link4.STL` | `465b82981ac4cf72fcfbad98fd88b76c01f01dcb141cfb7ee71728683aaf5786` |
| `Link5.STL` | `a03e1a3576c742efde8200ca57a2f5debf7cf08ee64041dfd1b0ba3b127e56eb` |
| `Link6.STL` | `a1067e6470fdf401eea27bb483d09b79a1de13907bf0e61d8073255600f7ed06` |
| `Link7.STL` | `a299b88450f64cd40c35bdebcee278e9ae15c8427478acddd2e3426cd55f30d8` |

Source of each file:
`https://raw.githubusercontent.com/RealManRobot/rm_models/cff49bb40f5ed0728505c03bff0e521a0dc21acd/GEN72/urdf/gen_72_b_description/meshes/<file>`.

## Origin of the model and the description

`GEN72.urdf` sits in the tree this package was made from next to the meshes. Its inertials equal those of
`sim/gen72.xml` and its joint origins and limits equal the description's original values. Upstream has the URDF at
`GEN72/urdf/gen_72_b_description/urdf/GEN72.urdf` (the path in the same directory as the meshes returns 404):
<https://github.com/RealManRobot/rm_models/blob/cff49bb40f5ed0728505c03bff0e521a0dc21acd/GEN72/urdf/gen_72_b_description/urdf/GEN72.urdf>.

SHA-256 comparison: the local copy `3caac647080ddb1debbbcfff4ce825edaece1717c52e57aca8ea84e0ccf3c94b` does NOT match
the upstream file at that commit, `d74186b84dfaecfb0a44e9db095def04f3d986b11470c39e2ff070df59d2bae7`. A line diff shows
the only differences are the mesh `filename=` attributes (`package://rm_description/meshes/GEN72/<name>.STL` upstream,
bare `<name>.STL` locally); every other line is identical. So the byte hash is not claimed to match; the content apart
from the mesh paths does.

## Licence of the upstream source (looked up 2026-12-04, read-only)

- The repository's root `LICENSE` at that commit is the Apache License 2.0 notice, "Copyright 2024 realman-robotics",
  with the standard permission and disclaimer paragraphs and the link to the licence:
  <https://github.com/RealManRobot/rm_models/blob/cff49bb40f5ed0728505c03bff0e521a0dc21acd/LICENSE>
  (SHA-256 `3b90eff737214780f85c57b20a69ae29abe05fc0b7053125c938367732776116`). It is the short notice, not the
  full licence text with its numbered sections. It is copied byte for byte to `LICENSES/rm_models.LICENSE`; the full
  text it refers to is `LICENSES/Apache-2.0.txt`.
- `GEN72/urdf/gen_72_b_description/package.xml` at that commit declares `<license>BSD</license>` (author "TODO"):
  <https://github.com/RealManRobot/rm_models/blob/cff49bb40f5ed0728505c03bff0e521a0dc21acd/GEN72/urdf/gen_72_b_description/package.xml>
  (SHA-256 `7b8f5902fdc87606881451de32a175f1ad50b472125b57aafbefb251fa93cd60`).

The two statements disagree (Apache-2.0 repository licence, BSD package declaration). Both are recorded here as
evidence; the final decision to publish is the repository owner's. The meshes here are unchanged.
