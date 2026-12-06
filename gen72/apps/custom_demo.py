#!/usr/bin/env python3
"""
Student template — write your own MoveGroup script.

Referenced by course Ch5 and Ch6. Edit the marked section below and run the generated flow `gen72_custom_demo`
(see the package README).

There is no hot reload. After every edit: stop the dataflow and run it again.
"""
import time
from dora_moveit.workflow.move_group import MoveGroup


def main():
    group = MoveGroup("gen72")
    scene = group.get_planning_scene_interface()  # noqa: F841 — available if you need it

    print("my_custom_demo connected to gen72. Edit this file to add your code.")

    # ============================================================
    # STUDENT: write your code below this line.
    #
    # Examples from course Ch5 / Ch6:
    #
    #   # Named pose
    #   group.set_named_target("home")
    #   group.go(wait=True)
    #
    #   # Joint goal
    #   group.go([1.57, -0.785, 0.0, -1.57, 0.0, 0.785, 0.0], wait=True)
    #
    #   # Cartesian pose goal (IK solved internally)
    #   group.set_pose_target([0.15, 0.1, 0.6])   # [x, y, z]: the tool keeps its orientation
    #   group.go(wait=True)
    #
    #   # Add / remove a collision object
    #   scene.add_box("box", [0.0, 0.0, 0.5], [0.1, 0.1, 0.5])
    #   scene.remove_world_object("box")
    # ============================================================

    time.sleep(1.0)  # keeps the process alive long enough to see output
    group.shutdown()


if __name__ == "__main__":
    main()
