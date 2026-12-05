"""The UR5e example's box is clear of the arm's poses around it under the core's collision model (no dora needed)."""
import importlib.util

import numpy as np

from helpers import REPO
from dora_moveit.collision_detection.arm_model import ArmCollisionModel
from dora_moveit.collision_detection.collision_lib import create_box
from dora_moveit.description.arm import load_arm_description
from dora_moveit.description.legacy import to_robot_config

# joints the arm reached in the example's step 3 (pose goal) and step 4 (end of the Cartesian path), as measured in
# a run of the sim flow; the box is added after step 4, and the next move starts from the end of step 4
POSE_GOAL_Q = [2.3805335754034886, -2.177367170195381, 1.7729340157365296, -0.33003616163018573, -0.567895008293453, 0.0]
CARTESIAN_END_Q = [2.7782222344909715, -2.029829322197549, 2.1020651085423974, -0.41775081656082447,
                   -0.25108100739119404, 0.0]


def test_box_is_clear_of_the_poses_around_it():
    spec = importlib.util.spec_from_file_location("ur5e_moveit_example_app", REPO / "ur5e" / "apps" / "moveit_example.py")
    app = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(app)
    desc = load_arm_description(REPO / "ur5e" / "arms" / "ur5e.arm.yaml")
    model = ArmCollisionModel.from_config(to_robot_config(desc))
    box = [create_box("obstacle_box", app.BOX_POSITION, app.BOX_SIZE)]
    home = np.array(desc.chains[0].named_poses["home"])
    for name, q in {"home": home, "joint goal": np.array(app.JOINT_GOAL), "pose goal": np.array(POSE_GOAL_Q),
                    "end of the Cartesian path": np.array(CARTESIAN_END_Q)}.items():
        assert model.first_collision(q, box) is None, name
