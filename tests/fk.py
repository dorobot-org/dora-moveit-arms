"""Forward kinematics of an arm description, written out joint by joint (the same math as
``dora_moveit.ik_solver.advanced_ik_solver.ForwardKinematics.compute_fk``), for tests that compare it with a model."""
import numpy as np

from dora_moveit.description.legacy import to_robot_config
from dora_moveit.ik_solver.advanced_ik_solver import ForwardKinematics


def _rpy(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def _axis_rotation(angle: float, axis) -> np.ndarray:
    a = np.array(axis if axis is not None else (0.0, 0.0, 1.0), dtype=float)
    norm = np.linalg.norm(a)
    if norm < 1e-10:  # the core treats a zero axis as no rotation
        return np.eye(3)
    a = a / norm
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def mount_transform(chain) -> np.ndarray:
    """4x4 pose of the chain's mount in its parent frame (the identity when the arm is mounted at the origin)."""
    T = np.eye(4)
    T[:3, :3] = _rpy(chain.mount_rpy)
    T[:3, 3] = chain.mount_xyz
    return T


def link_poses(desc, q: np.ndarray) -> list[np.ndarray]:
    """4x4 pose of the link of every controlled joint of the first chain, in the base frame (the mount is not
    applied; no tool offset): joint by joint, origin transform then rotation about the joint's axis."""
    T = np.eye(4)
    out = []
    for joint, angle in zip(desc.chains[0].joints, q):
        origin = np.eye(4)
        origin[:3, :3] = _rpy(joint.origin_rpy)
        origin[:3, 3] = joint.origin_xyz
        turn = np.eye(4)
        turn[:3, :3] = _axis_rotation(float(angle), joint.axis)
        T = T @ origin @ turn
        out.append(T.copy())
    return out


def tcp_position(desc, q: np.ndarray) -> np.ndarray:
    """The TCP position in the base frame: the core's ``compute_fk`` (includes the chain's ``tool_xyz``)."""
    position, _ = ForwardKinematics(to_robot_config(desc)).compute_fk(np.asarray(q, dtype=float))
    return np.array(position)
