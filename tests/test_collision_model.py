"""Every arm description's named poses are free of collisions under the core's collision model (no dora needed)."""
import numpy as np
import pytest

from helpers import REPO
from dora_moveit.collision_detection.arm_model import ArmCollisionModel
from dora_moveit.description.arm import load_arm_description
from dora_moveit.description.legacy import to_robot_config

DESCRIPTIONS = sorted(REPO.glob("*/arms/*.arm.yaml"))
RANDOM_POSES = 200
MIN_FREE_FRACTION = 0.20


@pytest.mark.parametrize("path", DESCRIPTIONS, ids=lambda p: p.name)
def test_named_poses_and_random_poses(path):
    desc = load_arm_description(path)
    model = ArmCollisionModel.from_config(to_robot_config(desc))
    for chain in desc.chains:
        for name, q in chain.named_poses.items():
            hit = model.first_collision(np.array(q), [])
            assert hit is None, f"{path.name}: named pose {name!r} collides: {hit}"
    joints = desc.chains[0].joints
    lower = np.array([j.lower for j in joints])
    upper = np.array([j.upper for j in joints])
    rng = np.random.default_rng(0)
    free = sum(model.first_collision(rng.uniform(lower, upper), []) is None for _ in range(RANDOM_POSES))
    assert free / RANDOM_POSES > MIN_FREE_FRACTION, f"{path.name}: only {free}/{RANDOM_POSES} random poses are free"
