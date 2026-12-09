"""Every arm description names a pose away from each of its named poses (no dora needed).

The adapters start the arm in a named pose (the fake in REF_INITIAL_POSE, default ``home``; dora-mujoco in
SIM_INITIAL_POSE), and the arm-exec conformance suite's plan_only and move steps go to the named pose farthest from
where the arm is: when that pose is within the arrival tolerance there is nothing to plan and the step fails.
"""
import pytest

from helpers import REPO
from dora_moveit.conformance.arm_api.checks import REACH_TOL
from dora_moveit.conformance.arm_exec.checks import distance, far_pose
from dora_moveit.description.arm import load_arm_description

DESCRIPTIONS = sorted(REPO.glob("*/arms/*.arm.yaml"))


@pytest.mark.parametrize("path", DESCRIPTIONS, ids=lambda p: p.name)
def test_every_named_pose_has_a_far_pose_to_plan_to(path):
    for chain in load_arm_description(path).chains:
        for start, q in chain.named_poses.items():
            name, pose = far_pose(q, chain)
            assert distance(pose, q) > REACH_TOL, (
                f"{path.name}: from {start!r} every named pose is within {REACH_TOL} rad: nothing to plan")
