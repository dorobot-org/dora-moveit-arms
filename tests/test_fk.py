"""Forward kinematics of the arm description against the MuJoCo model, for every package.

Poses are compared in the description's mount frame: MuJoCo's world frame composed with the main chain's ``mount``
(xyz, rpy; ``mount.parent`` must be ``world``). The description's link poses are relative to that mount, so they are
compared with the model's poses expressed in it. For a mount at the origin this is the world frame.
"""
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np
import pytest

from helpers import packages
from fk import link_poses, mount_transform, tcp_position
from dora_moveit.description.package import load_package
from dora_mujoco.arm_adapter import JointMap


@dataclass(frozen=True)
class FkCase:
    arm: str                                   # the arm in the package
    sim_adapter: str                           # the adapter whose model is compared
    tcp_site: str | None                       # a MuJoCo site at the TCP, or None when the model has none
    frame_offsets: dict[str, np.ndarray] = field(default_factory=dict)
    # joint name (description) -> constant rotation R with R_description = R_mujoco_body @ R, for models whose body
    # frames are turned against the description's link frames


FK_CASES: dict[str, FkCase] = {
    "g1": FkCase("g1", "g1_sim", "g1_tcp", {}),
    "lebai_lm3": FkCase("lm3", "lm3_sim", None, {}),
    "ur5e": FkCase("ur5e", "ur5e_sim", "ee_site", {}),
    "so101": FkCase("so101", "so101_sim", "pinch", {}),
    "gen72": FkCase("gen72", "gen72_sim", None, {}),
}


def _cases():
    return [pytest.param(p, id=p.name) for p in packages()]


def _setup(pkg: Path):
    case = FK_CASES.get(pkg.name)
    assert case is not None, f"no FK_CASES entry for package {pkg.name}: add one to tests/test_fk.py"
    package = load_package(pkg)
    adapter = package.adapters[case.sim_adapter]
    desc = package.arm(case.arm)
    model = mujoco.MjModel.from_xml_path(str(adapter.model))
    raw = adapter.env.get("ARM_JOINT_MAP")
    jm = JointMap.load(model, desc, Path(raw.replace("@PKG@", str(pkg))) if raw else None)
    return case, desc, model, jm


def _pose(data, body_id: int) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = data.xmat[body_id].reshape(3, 3)
    T[:3, 3] = data.xpos[body_id]
    return T


def _test_poses(desc):
    chain = desc.chains[0]
    lower = np.array([j.lower for j in chain.joints])
    upper = np.array([j.upper for j in chain.joints])
    rng = np.random.default_rng(0)
    qs = [np.zeros(len(chain.joints))] + [np.array(q) for q in chain.named_poses.values()]
    qs += [rng.uniform(lower, upper) for _ in range(5)]
    return qs


def _mount_frame(desc) -> np.ndarray:
    chain = desc.chains[0]
    assert chain.mount_parent == "world", "FK test supports mount.parent: world only"
    return mount_transform(chain)


@pytest.mark.parametrize("pkg", _cases())
def test_link_poses_match_model(pkg):
    case, desc, model, jm = _setup(pkg)
    chain = desc.chains[0]
    data = mujoco.MjData(model)
    mount_inv = np.linalg.inv(_mount_frame(desc))
    for q in _test_poses(desc):
        data.qpos[:] = 0
        data.qpos[jm.qpos_index[chain.name]] = q
        mujoco.mj_forward(model, data)
        poses = link_poses(desc, q)
        assert len(poses) == len(chain.joints)
        for k, joint in enumerate(chain.joints):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jm.mujoco_names[chain.name][k])
            T_mj = mount_inv @ _pose(data, model.jnt_bodyid[jid])
            T_desc = poses[k]
            offset = case.frame_offsets.get(joint.name, np.eye(3))
            np.testing.assert_allclose(T_mj[:3, 3], T_desc[:3, 3], atol=1e-6, err_msg=f"{joint.name} position, q={q}")
            np.testing.assert_allclose(T_mj[:3, :3] @ offset, T_desc[:3, :3], atol=1e-6,
                                       err_msg=f"{joint.name} orientation, q={q}")


@pytest.mark.parametrize("pkg", _cases())
def test_tcp_position_matches_site(pkg):
    case, desc, model, jm = _setup(pkg)
    if case.tcp_site is None:
        pytest.skip(f"{pkg.name}: the model has no TCP site")
    chain = desc.chains[0]
    data = mujoco.MjData(model)
    mount_inv = np.linalg.inv(_mount_frame(desc))
    site = model.site(case.tcp_site).id
    for q in _test_poses(desc):
        data.qpos[:] = 0
        data.qpos[jm.qpos_index[chain.name]] = q
        mujoco.mj_forward(model, data)
        site_pos = (mount_inv @ np.append(data.site_xpos[site], 1.0))[:3]
        expected = tcp_position(desc, q)
        np.testing.assert_allclose(site_pos, expected, atol=1e-6, err_msg=f"q={q}")


@pytest.mark.parametrize("pkg", _cases())
def test_fk_helper_matches_core(pkg):
    """tests/fk.py must not drift from the core's ForwardKinematics: same TCP orientation, and the same position
    (the core adds the chain's tool offset, which the helper's link poses do not include)."""
    from dora_moveit.description.legacy import to_robot_config
    from dora_moveit.ik_solver.advanced_ik_solver import ForwardKinematics

    _, desc, _, _ = _setup(pkg)
    chain = desc.chains[0]
    fk = ForwardKinematics(to_robot_config(desc))
    for q in _test_poses(desc):
        last = link_poses(desc, q)[-1]
        position, rotation = fk.compute_fk(np.asarray(q, dtype=float))
        np.testing.assert_allclose(rotation, last[:3, :3], atol=1e-9, err_msg=f"orientation, q={q}")
        if chain.tool_xyz is None:
            np.testing.assert_allclose(position, last[:3, 3], atol=1e-9, err_msg=f"position, q={q}")
        np.testing.assert_allclose(tcp_position(desc, q), position, atol=1e-12)
