#!/usr/bin/env python3
"""MoveGroup example for the GEN72: six moves, each checked.

Goes to the named pose ``home``, to a joint-space goal, to a Cartesian pose goal (inverse kinematics inside the
planner), along a Cartesian path (down 10 cm, then 10 cm sideways), back to ``home`` with a box in the planning scene,
and to ``home`` once more. After each move it prints ``[moveit_example] step <n> <label>: ok``; a move that fails
prints ``[moveit_example] step <n> <label>: FAILED (<reason>)`` and the app exits with status 1.

The Cartesian path is also compared with its goal: once ``execute()`` returns True, the measured joints are compared
with the last point of the trajectory, and the app prints
``[moveit_example] cartesian: succeeded, fraction <f>, arrival error <e> rad``. An error above the contract's arrival
tolerance (0.02 rad), or a path that is less than half planned, is a failure.

After the last move it prints ``Back at home. Example complete!`` and exits.
"""

import sys
import time

import numpy as np

# the box added in step 5; tests/test_avoidance_scene.py checks that the goals before and after it are clear of it
BOX_POSITION = [-0.2, -0.15, 0.5]  # centre, m
BOX_SIZE = [0.1, 0.1, 0.5]  # full edge lengths, m

JOINT_GOAL = [1.57, -0.785, 0.0, -1.57, 0.0, 0.785, 0.0]  # step 2

SETTLE_S = 0.5  # keep reading arm_joint_state this long after a move before judging the arrival


def fail(step, label, why):
    print(f"[moveit_example] step {step} {label}: FAILED ({why})", flush=True)
    sys.exit(1)


def main():
    from dora_moveit.controller.messages import DEFAULTS
    from dora_moveit.workflow.move_group import MoveGroup

    group = MoveGroup("gen72")
    scene = group.get_planning_scene_interface()
    # Every `if group.is_stopped: return` below leaves silently, without the completion line, so a regression check
    # that requires "Example complete!" and six ok steps catches a run that was cut short.
    try:
        print("=" * 60)
        print("  Dora-MoveIt MoveGroup Example - GEN72")
        print("  (ROS MoveIt-style API on dora-rs dataflow)")
        print("=" * 60)

        # 1. Move to a named pose
        print("\n--- 1. Named pose: 'home' ---", flush=True)
        group.set_named_target("home")
        moved = group.go(wait=True)
        group.stop()
        if group.is_stopped:
            return
        if not moved:
            fail(1, "home", "go() returned False")
        print("[moveit_example] step 1 home: ok", flush=True)
        time.sleep(1)

        # 2. Move to a joint-space goal
        print("\n--- 2. Joint-space goal ---", flush=True)
        joint_goal = list(JOINT_GOAL)  # base 90 degrees, shoulder tilt, elbow bend, wrist tilt
        moved = group.go(joint_goal, wait=True)
        group.stop()
        if group.is_stopped:
            return
        if not moved:
            fail(2, "joint_goal", "go() returned False")
        print(f"Reached joint goal: {[round(j, 2) for j in joint_goal]}", flush=True)
        print("[moveit_example] step 2 joint_goal: ok", flush=True)
        time.sleep(1)

        # 3. Move to a Cartesian pose goal (IK solved internally)
        print("\n--- 3. Cartesian pose goal ---", flush=True)
        pose_goal = [0.15, 0.1, 0.6]  # [x, y, z]: position only, the tool keeps its current orientation
        group.set_pose_target(pose_goal)
        moved = group.go(wait=True)
        group.stop()
        group.clear_pose_targets()
        if group.is_stopped:
            return
        if not moved:
            fail(3, "pose_goal", "go() returned False (IK or planning)")
        pos, _ = group.get_current_pose()
        print(f"Reached Cartesian pose: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}]", flush=True)
        print("[moveit_example] step 3 pose_goal: ok", flush=True)
        time.sleep(1)

        # 4. Cartesian path (straight lines in the workspace)
        print("\n--- 4. Cartesian path ---", flush=True)
        current_pos, _ = group.get_current_pose()
        # position only ([x, y, z]): the tool keeps its current orientation along the path
        waypoints = [
            [current_pos[0], current_pos[1], current_pos[2] - 0.1],        # down 10 cm
            [current_pos[0], current_pos[1] + 0.1, current_pos[2] - 0.1],  # sideways 10 cm
        ]
        trajectory, fraction = group.compute_cartesian_path(waypoints, eef_step=0.01)
        print(f"Cartesian path: {len(trajectory)} waypoints, {fraction * 100:.0f}% achieved", flush=True)
        # the example accepts a partial path (fraction above 0.5, as upstream); the regression requires 1.00
        if fraction <= 0.5:
            fail(4, "cartesian", f"fraction {fraction:.2f}, too many IK failures")
        executed = group.execute(trajectory, wait=True)
        if group.is_stopped:
            return
        if not executed:
            fail(4, "cartesian", "execute() returned False")
        group._poll_until(lambda: False, timeout=SETTLE_S)
        q = np.array(group.get_current_joint_values())
        error = float(np.max(np.abs(q - np.array(trajectory[-1]))))
        if error > DEFAULTS.arrival_tolerance:
            fail(4, "cartesian", f"arrival error {error:.4f} rad > {DEFAULTS.arrival_tolerance} rad")
        print(f"[moveit_example] cartesian: succeeded, fraction {fraction:.2f}, arrival error {error:.4f} rad",
              flush=True)
        print("[moveit_example] step 4 cartesian: ok", flush=True)
        time.sleep(1)

        # 5. Add a collision object, then plan with it in the scene
        print("\n--- 5. Collision object ---", flush=True)
        scene.add_box("obstacle_box", BOX_POSITION, BOX_SIZE)
        print(f"Added obstacle_box at {BOX_POSITION}, size {BOX_SIZE}", flush=True)
        time.sleep(1)
        group.set_named_target("home")
        moved = group.go(wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(5, "home_with_obstacle", "go() returned False")
        print("Reached home with the box in the planning scene", flush=True)
        print("[moveit_example] step 5 home_with_obstacle: ok", flush=True)
        scene.remove_world_object("obstacle_box")
        print("Removed obstacle_box", flush=True)
        time.sleep(1)

        # Return to home and finish
        print("\n--- Done ---", flush=True)
        group.set_named_target("home")
        moved = group.go(wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(6, "home_final", "go() returned False")
        print("[moveit_example] step 6 home_final: ok", flush=True)
        print("Back at home. Example complete!", flush=True)
    finally:
        group.shutdown()


if __name__ == "__main__":
    main()
