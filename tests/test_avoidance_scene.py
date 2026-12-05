"""The GEN72 demo scenes are consistent with the core's collision model (no dora needed).

The avoidance box must not touch ``home`` or the goal, and must block the straight joint-space line between them, so
that the planner has to detour. The box of the MoveGroup example must be clear of the goals around it.
"""
import importlib.util

import numpy as np
import pytest

from helpers import REPO
from dora_moveit.collision_detection.arm_model import ArmCollisionModel
from dora_moveit.collision_detection.collision_lib import create_box
from dora_moveit.description.arm import load_arm_description
from dora_moveit.description.legacy import to_robot_config

ARM = REPO / "gen72" / "arms" / "gen72.arm.yaml"


def load_app(name):
    spec = importlib.util.spec_from_file_location(f"gen72_{name}_app", REPO / "gen72" / "apps" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def desc():
    return load_arm_description(ARM)


@pytest.fixture(scope="module")
def model(desc):
    return ArmCollisionModel.from_config(to_robot_config(desc))


@pytest.fixture(scope="module")
def home(desc):
    return np.array(desc.chains[0].named_poses["home"])


def test_avoidance_box_blocks_the_straight_line_only(model, home):
    app = load_app("avoidance")
    box = [create_box("obstacle_box", app.OBSTACLE_POSITION, app.OBSTACLE_SIZE)]
    goal = np.array(app.JOINT_GOAL)
    assert model.first_collision(home, box) is None
    assert model.first_collision(goal, box) is None
    steps = int(np.ceil(np.max(np.abs(goal - home)) / 0.05))
    line = [home + (goal - home) * t for t in np.linspace(0.0, 1.0, steps + 1)]
    hits = [q for q in line if model.first_collision(q, box) is not None]
    assert hits, "the straight line from home to the goal does not touch the box: the demo would prove nothing"


def test_min_clearance_helper(model, home):
    app = load_app("avoidance")
    far = app.min_clearance([home], model, [5.0, 5.0, 0.5], app.OBSTACLE_SIZE)
    assert far > 1.0
    inside = app.min_clearance([home], model, model.sphere_centers(home)[3].tolist(), app.OBSTACLE_SIZE)
    assert inside <= 0.0
    assert app.min_clearance([], model, app.OBSTACLE_POSITION, app.OBSTACLE_SIZE) is None


def test_moveit_example_box_is_clear_of_its_goals(model, home):
    app = load_app("moveit_example")
    box = [create_box("obstacle_box", app.BOX_POSITION, app.BOX_SIZE)]
    assert model.first_collision(home, box) is None  # the move made with the box in the scene
    assert model.first_collision(np.array(app.JOINT_GOAL), box) is None  # the step before the box is added
