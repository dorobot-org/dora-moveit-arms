#!/usr/bin/env python3
"""Single-arm grasping sequence for the GEN72: seven motions, each checked.

Goes to ``home``, then: above the object, descend to the object, close the gripper (simulated, no motion), lift,
traverse to the target, descend and place (the gripper opening is simulated), and back to ``home``. That is seven
motion calls; after each it prints ``[grasping] step <n> <label>: ok`` (n counts the motion calls, 1 to 7, so it is
not the ``[k/7]`` of the progress lines, which also count the simulated gripper step). A motion that fails prints
``[grasping] step <n> <label>: FAILED (<reason>)`` and the app exits with status 1. After the last motion it prints
``Grasping sequence complete.`` and exits.
"""
import sys
import time

from dora_moveit.workflow.move_group import MoveGroup


def fail(step, label, why):
    print(f"[grasping] step {step} {label}: FAILED ({why})", flush=True)
    sys.exit(1)


def main():
    group = MoveGroup("gen72")
    # `if group.is_stopped: return` leaves silently without the completion line, so a run that was cut short is
    # caught by a check that requires "Grasping sequence complete." and seven ok steps.
    try:
        print("=" * 60)
        print("  GEN72 Single-Arm Grasping Demo")
        print("=" * 60)

        # Home first
        group.set_named_target("home")
        moved = group.go(wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(1, "start_home", "go() returned False")
        print("[grasping] step 1 start_home: ok", flush=True)
        time.sleep(1.0)

        above_object = [0.0, 0.3, 0.0, -1.0, 0.0, 0.5, 0.0]
        near_object = [0.0, 0.5, 0.0, -1.2, 0.0, 0.5, 0.0]
        above_target = [1.0, 0.3, 0.0, -1.0, 0.0, 0.5, 0.0]
        near_target = [1.0, 0.5, 0.0, -1.2, 0.0, 0.5, 0.0]

        print("\n[1/7] Move above object", flush=True)
        moved = group.go(above_object, wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(2, "above_object", "go() returned False")
        print("[grasping] step 2 above_object: ok", flush=True)
        time.sleep(0.5)

        print("[2/7] Descend to object", flush=True)
        moved = group.go(near_object, wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(3, "near_object", "go() returned False")
        print("[grasping] step 3 near_object: ok", flush=True)
        time.sleep(0.5)

        print("[3/7] Close gripper (simulated)", flush=True)
        time.sleep(0.5)

        print("[4/7] Lift object", flush=True)
        moved = group.go(above_object, wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(4, "lift", "go() returned False")
        print("[grasping] step 4 lift: ok", flush=True)
        time.sleep(0.5)

        print("[5/7] Traverse to target", flush=True)
        moved = group.go(above_target, wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(5, "above_target", "go() returned False")
        print("[grasping] step 5 above_target: ok", flush=True)
        time.sleep(0.5)

        print("[6/7] Descend, place, open gripper (simulated)", flush=True)
        moved = group.go(near_target, wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(6, "near_target", "go() returned False")
        print("[grasping] step 6 near_target: ok", flush=True)
        time.sleep(0.5)

        print("[7/7] Return home", flush=True)
        group.set_named_target("home")
        moved = group.go(wait=True)
        if group.is_stopped:
            return
        if not moved:
            fail(7, "home", "go() returned False")
        print("[grasping] step 7 home: ok", flush=True)

        print("\nGrasping sequence complete.", flush=True)
    finally:
        group.shutdown()


if __name__ == "__main__":
    main()
