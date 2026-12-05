#!/usr/bin/env python3
"""Scene-update demo for the GEN72: a box is added to the planning scene, the arm moves, the box is removed.

Three motions, each checked: ``home``, a joint-space goal with the box in the planning scene, ``home`` again. After
each motion the app prints ``[avoidance] step <n> <label>: ok``; a motion that fails prints
``[avoidance] step <n> <label>: FAILED (<reason>)`` and the app exits with status 1. The last line is
``Avoidance demo complete.``, and the app then exits.

The box stands where the straight joint-space line from ``home`` to the goal would hit it, while ``home`` and the goal
are both clear of it, so the ``ompl`` planner has to detour. After motion 2 the app takes the path the arm really
followed (the ``arm_joint_state`` messages) and prints ``[avoidance] min clearance to obstacle_box: <d> m``, the
smallest distance from any collision sphere of the arm's description to the box (sphere radius counted, margin not);
a clearance of zero or less is a failure.

``APP_PROBE=1`` (off by default) replaces motion 2 with a stop / estop / release probe of
the arm controller contract: 0.5 s into the motion ``stop()``, then ``estop()``, a ``go()`` that must be refused,
``release()`` and a ``go()`` that must succeed. It prints one ``[APP_PROBE] result {...}`` line and then
``[APP_PROBE] PASS {...}`` or ``[APP_PROBE] FAIL {...}`` (exit status 1). All of these must hold for PASS:

* ``stop()`` returned True, and the execution that was running is no longer ``running`` afterwards;
* ``go_while_estopped`` is False;
* ``displacement_while_estopped`` is below ``DEFAULTS.still_position_eps + 0.002`` rad;
* ``release()`` returned True;
* ``go_after_release`` is True.

The probe's own ``go()`` calls print ``[avoidance] probe ...`` lines, not step lines. With the probe on, step 2 is the
probe (``ok`` when it passed), so there are still three steps. A failed probe leaves the arm released if the release
worked; the app exits with status 1 either way.
"""

import json
import os
import sys
import time

import numpy as np

STOP_PROBE = os.environ.get("APP_PROBE", "0") == "1"

# The scene: a box the straight line from home to JOINT_GOAL passes through (tests/test_avoidance_scene.py checks it)
OBSTACLE_POSITION = [-0.2, -0.15, 0.5]  # centre, m
OBSTACLE_SIZE = [0.1, 0.1, 0.5]  # full edge lengths, m
JOINT_GOAL = [1.57, -0.785, 0.0, -1.57, 0.0, 0.785, 0.0]


def fail(step, label, why):
    print(f"[avoidance] step {step} {label}: FAILED ({why})", flush=True)
    sys.exit(1)


def _json(value):
    return json.loads(bytes(value.to_pylist()).decode("utf-8"))


def min_clearance(path, model, box_position, box_size):
    """Smallest distance from an arm sphere surface to the axis-aligned box over the joint-space ``path``.

    ``model`` is a core ``ArmCollisionModel``; returns None for an empty path.
    """
    if not len(path):
        return None
    lo = np.asarray(box_position, dtype=float) - np.asarray(box_size, dtype=float) / 2
    hi = np.asarray(box_position, dtype=float) + np.asarray(box_size, dtype=float) / 2
    best = float("inf")
    for q in path:
        centers = model.sphere_centers(np.asarray(q, dtype=float))
        dist = np.linalg.norm(centers - np.clip(centers, lo, hi), axis=1) - model.radii
        best = min(best, float(dist.min()))
    return best


def arm_model():
    """The collision model of the GEN72 description in this package."""
    from pathlib import Path

    from dora_moveit.collision_detection.arm_model import ArmCollisionModel
    from dora_moveit.description.arm import load_arm_description
    from dora_moveit.description.legacy import to_robot_config

    path = Path(__file__).resolve().parent.parent / "arms" / "gen72.arm.yaml"
    return ArmCollisionModel.from_config(to_robot_config(load_arm_description(path)))


def stop_final_state(run_id, status):
    """The state condition 1 judges: that of the probe's own execution after ``stop()``.

    ``run_id`` is the id of the execution the probe saw ``running`` (None when its motion never reached
    ``running``); ``status`` is the last ``execution_status`` seen. Returns ``"never_running"`` without ``run_id``, ``"running"`` when the last status is
    still ``running`` or belongs to another execution, otherwise the state reported for ``run_id``.
    """
    if run_id is None:
        return "never_running"
    if status.get("id") != run_id:
        return "running"
    return status.get("state") or "running"


def stop_probe(group, joint_goal):
    """Stop, estop and release during a real motion; returns ``(passed, result)`` and prints the result.

    Watches ``execution_status`` (the executor's state) and ``gate_status`` (the estop latch) next to MoveGroup, and
    reads the arm's joints through MoveGroup, which parses ``arm_joint_state`` in ``handle_event``. Uses one
    MoveGroup internal: its event pump ``_poll_until``, to wait while events flow.
    """
    from dora_moveit.controller.messages import DEFAULTS

    seen = {"exec": {}, "gate": {}, "q": None}
    handle = group.handle_event

    def watch(event):
        handle(event)
        if event.get("type") != "INPUT":
            return
        if event["id"] == "execution_status":
            seen["exec"] = _json(event["value"])
        elif event["id"] == "gate_status":
            seen["gate"] = _json(event["value"])
        elif event["id"] == "arm_joint_state":
            seen["q"] = np.array(group.get_current_joint_values())  # what handle() just parsed

    group.handle_event = watch
    pump = group._poll_until
    result = {}
    try:
        print("[avoidance] probe: go(wait=False), then stop(), estop(), go(), release(), go()", flush=True)
        group.go(joint_goal, wait=False)
        # ``seen`` starts empty and only holds what arrived since the probe began, so a ``running`` status here
        # belongs to the probe's own execution (an earlier execution keeps reporting its final state, never ``running``)
        reached_running = pump(lambda: seen["exec"].get("state") == "running", timeout=10.0)
        run_id = seen["exec"].get("id") if reached_running else None
        t_run, q_run = time.monotonic(), seen["q"]
        pump(lambda: False, timeout=0.5)
        moved = float(np.max(np.abs(seen["q"] - q_run))) if q_run is not None and seen["q"] is not None else None
        result["moving_when_stopped"] = (f"{time.monotonic() - t_run:.2f} s after start, "
                                         f"moved {moved if moved is None else round(moved, 3)} rad")
        result["stop"] = group.stop()
        if run_id is not None:
            pump(lambda: seen["exec"].get("id") == run_id and seen["exec"].get("state") != "running", timeout=2.0)
        final_state = stop_final_state(run_id, seen["exec"])
        result["exec_after_stop"] = f'{run_id} {seen["exec"].get("state")} ({seen["exec"].get("reason")})'
        result["final_state"] = final_state

        group.estop("avoidance_probe")
        pump(lambda: seen["gate"].get("latched") is True, timeout=2.0)
        seen["q"] = None
        pump(lambda: seen["q"] is not None, timeout=1.0)
        q0 = seen["q"]
        result["go_while_estopped"] = group.go(joint_goal, wait=True, timeout=10.0)
        pump(lambda: False, timeout=1.0)
        result["displacement_while_estopped"] = (
            float(np.max(np.abs(seen["q"] - q0))) if q0 is not None and seen["q"] is not None else None)

        result["release"] = group.release()
        result["go_after_release"] = group.go(joint_goal, wait=True)
    finally:
        group.handle_event = handle
    print(f"[APP_PROBE] result {result}", flush=True)

    limit = DEFAULTS.still_position_eps + 0.002
    displacement = result["displacement_while_estopped"]
    passed = (result["stop"] is True and result["final_state"] in ("stopped", "cancelled")
              and result["go_while_estopped"] is False
              and displacement is not None and displacement < limit
              and result["release"] is True
              and result["go_after_release"] is True)
    print(f"[APP_PROBE] {'PASS' if passed else 'FAIL'} stop={result['stop']} final_state={result['final_state']} "
          f"go_while_estopped={result['go_while_estopped']} displacement_while_estopped={displacement} "
          f"(limit {limit:.4f}) release={result['release']} go_after_release={result['go_after_release']}",
          flush=True)
    return passed, result


def main():
    from dora_moveit.workflow.move_group import MoveGroup

    group = MoveGroup("gen72")
    scene = group.get_planning_scene_interface()
    try:
        print("=" * 60)
        print("  GEN72 Single-Arm Scene-Update Demo")
        print("=" * 60)

        # Start at home
        group.set_named_target("home")
        moved = group.go(wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(1, "home", "go() returned False")
        print("[avoidance] step 1 home: ok", flush=True)
        time.sleep(1.0)

        # Drop a box in front of the arm
        print(f"\n[1/4] Adding obstacle_box at {OBSTACLE_POSITION} size {OBSTACLE_SIZE}")
        scene.add_box("obstacle_box", OBSTACLE_POSITION, OBSTACLE_SIZE)
        time.sleep(1.0)

        # Move to a joint target on the far side; the straight line there is blocked by the box, so the plan detours
        print("[2/4] Planning to joint target with the box in the planning scene")
        joint_goal = JOINT_GOAL
        path = []
        handle = group.handle_event

        def record(event):
            handle(event)
            if event.get("type") == "INPUT" and event["id"] == "arm_joint_state":
                path.append(list(group.get_current_joint_values()))  # what handle() just parsed

        group.handle_event = record
        if STOP_PROBE:
            passed, _ = stop_probe(group, joint_goal)
            if group.is_stopped:
                return
            if not passed:
                fail(2, "joint_goal", "stop probe failed, see [APP_PROBE] FAIL")
            success = True
        else:
            success = group.go(joint_goal, wait=True)
            if group.is_stopped:
                return
        print(f"    result: {'reached target' if success else 'planning failed'}")
        if not success:
            fail(2, "joint_goal", "go() returned False")
        group.handle_event = handle
        clearance = min_clearance(path, arm_model(), OBSTACLE_POSITION, OBSTACLE_SIZE)
        if clearance is None:
            fail(2, "joint_goal", "no arm_joint_state received during the motion")
        print(f"[avoidance] min clearance to obstacle_box: {clearance:.4f} m ({len(path)} states)", flush=True)
        if clearance <= 0.0:
            fail(2, "joint_goal", f"the arm touched obstacle_box (clearance {clearance:.4f} m)")
        print("[avoidance] step 2 joint_goal: ok", flush=True)
        time.sleep(1.0)

        print("[3/4] Return home (the box is still in the planning scene)")
        group.set_named_target("home")
        moved = group.go(wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(3, "home_with_obstacle", "go() returned False")
        print("[avoidance] step 3 home_with_obstacle: ok", flush=True)
        time.sleep(1.0)

        print("[4/4] Removing obstacle_box")
        scene.remove_world_object("obstacle_box")

        print("\nAvoidance demo complete.")
    finally:
        group.shutdown()


if __name__ == "__main__":
    main()
