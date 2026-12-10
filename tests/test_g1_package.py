"""G1 left-arm package integration, using the same discovery path as every other arm."""
import subprocess
import sys
import xml.etree.ElementTree as ET
import shutil

import numpy as np
from scipy.spatial.transform import Rotation

from dora_moveit.description.package import load_package
from fk import link_poses

from helpers import REPO, packages


def test_g1_package_is_discoverable():
    assert "g1" in {p.name for p in packages()}, "the G1 arm package is missing"


def test_g1_generated_model_and_description_are_reproducible():
    result = subprocess.run(
        [sys.executable, str(REPO / "g1" / "sim" / "generate.py"), "--check"],
        capture_output=True, text=True, timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_g1_generator_refuses_a_modified_pinned_source(tmp_path):
    sim = tmp_path / "sim"
    shutil.copytree(REPO / "g1" / "sim", sim)
    source = sim / "g1_source.urdf"
    source.write_text(source.read_text().replace('effort="25"', 'effort="24"', 1))
    result = subprocess.run([sys.executable, str(sim / "generate.py")], capture_output=True, text=True, timeout=30)
    assert result.returncode != 0, "a modified source must not be presented as the pinned official model"
    assert not (tmp_path / "arms" / "g1.arm.yaml").exists()


def test_g1_fk_matches_pinned_urdf_in_the_shoulder_frame():
    """Catch a copied wrong axis/origin even if both generated assets share that error."""
    desc = load_package(REPO / "g1").arm("g1")
    source = ET.parse(REPO / "g1" / "sim" / "g1_source.urdf").getroot()
    source_joints = {j.get("name"): j for j in source.findall("joint")}
    joints = desc.chains[0].joints
    assert [j.name for j in joints] == [
        "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
        "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    ]
    anchor = np.eye(4)
    anchor[:3, :3] = Rotation.from_euler("xyz", [0.27931, 0.000054949, -0.00019159]).as_matrix()
    anchor[:3, 3] = [0.0039563, 0.10022, 0.24778]
    for q in ([0.0] * 7, [-0.15, 0.4, -0.1, 1.0, 0.0, 0.0, 0.0],
              [-0.65, 0.4, -0.15, 1.35, 0.0, 0.1, -0.1]):
        T = np.eye(4)
        expected = []
        for joint, angle in zip(joints, q):
            raw = source_joints[joint.name]
            origin = raw.find("origin")
            offset = np.eye(4)
            offset[:3, 3] = [float(x) for x in origin.get("xyz").split()]
            offset[:3, :3] = Rotation.from_euler("xyz", [float(x) for x in origin.get("rpy").split()]).as_matrix()
            turn = np.eye(4)
            axis = np.array([float(x) for x in raw.find("axis").get("xyz").split()])
            turn[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
            T = T @ offset @ turn
            expected.append(np.linalg.inv(anchor) @ T)
        for actual, want in zip(link_poses(desc, np.asarray(q)), expected):
            np.testing.assert_allclose(actual, want, atol=1e-10)


def test_g1_has_five_distinct_predefined_targets():
    chain = load_package(REPO / "g1").arm("g1").chains[0]
    poses = {tuple(q) for q in chain.named_poses.values()}
    assert len(poses) >= 5
    assert all(len(q) == 7 for q in poses)
