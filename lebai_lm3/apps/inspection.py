"""Run the LM3 multi-view inspection sequence with optional camera capture.

Goes to three inspection viewpoints (inverse kinematics, then a planned move) and back to home: four moves. After
each move it prints ``[inspection] step <n> <label>: ok``; a viewpoint with no IK solution or a move that fails
prints ``[inspection] step <n> <label>: FAILED (<reason>)`` and exits with status 1. After the last move it prints
``[inspection] Inspection complete. Returned home.``

CAPTURE_CAMERA_INDEX: camera number for OpenCV; empty (the default) means no camera, and OpenCV is not imported.
CAPTURE_OUTPUT_DIR: where the captures go; empty means ``result_captures`` in the node's working directory.
"""

from datetime import datetime
import os
from pathlib import Path
import sys

import numpy as np
from dora import Node

from dora_moveit.workflow.move_group import MoveGroup


# Legacy inspection viewpoints. XYZ is in meters, and RPY is in degrees.
VIEWS = {
    "view1": (-0.299, -0.130, 0.710, 16, -85, 28),
    "view2": (-0.304, -0.169, 0.776, 175, -71, -127),
    "view3": (-0.530, 0.037, 0.549, -97, -21, 179),
}


def fail(step, label, why):
    print(f"[inspection] step {step} {label}: FAILED ({why})", flush=True)
    sys.exit(1)


def main():
    # Every `if group.is_stopped: return` below leaves silently, without the completion line, so a regression check
    # that requires "Inspection complete. Returned home." and four ok steps catches a run that was cut short.
    node = Node()
    group = MoveGroup("lm3", node=node)
    camera = None
    try:
        camera_index = os.getenv("CAPTURE_CAMERA_INDEX")
        if camera_index:
            import cv2

            camera = cv2.VideoCapture(int(camera_index))
            if not camera.isOpened():
                raise RuntimeError(f"Could not open camera {camera_index}")
            capture_dir = Path(os.getenv("CAPTURE_OUTPUT_DIR") or "result_captures")
            capture_dir.mkdir(parents=True, exist_ok=True)

        for step, (name, view) in enumerate(VIEWS.items(), start=1):
            pose = np.array(view, dtype=float)
            pose[3:] = np.deg2rad(pose[3:])
            joints = group.compute_ik(pose, timeout=20.0)
            if group.is_stopped:
                return
            if joints is None:
                # Retry nearby positions if the original viewpoint is unreachable.
                for offset in ((0, 0, -0.03), (0.03, 0, 0), (-0.03, 0, 0), (0, 0.03, 0)):
                    nearby = pose.copy()
                    nearby[:3] += offset
                    joints = group.compute_ik(nearby, timeout=20.0)
                    if group.is_stopped:
                        return
                    if joints is not None:
                        break
                else:
                    fail(step, name, "no reachable inspection pose")
            moved = group.go(joints, timeout=120.0)
            if group.is_stopped:
                return
            if not moved:
                fail(step, name, "go() returned False")
            print(f"[inspection] step {step} {name}: ok", flush=True)

            if camera is not None:
                path = capture_dir / f"{name}_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
                try:
                    captured, frame = camera.read()
                    if captured and cv2.imwrite(str(path), frame):
                        print(f"[inspection] Saved {path}", flush=True)
                    else:
                        print(f"[inspection] Could not save capture for {name} to {path}", flush=True)
                except cv2.error as exc:
                    print(f"[inspection] Camera error at {name}: {exc}", flush=True)

        group.set_named_target("home")
        moved = group.go(timeout=120.0)
        if group.is_stopped:
            return
        if not moved:
            fail(len(VIEWS) + 1, "home", "go() returned False")
        print(f"[inspection] step {len(VIEWS) + 1} home: ok", flush=True)
        print("[inspection] Inspection complete. Returned home.", flush=True)
    finally:
        if camera is not None:
            camera.release()
        group.shutdown()


if __name__ == "__main__":
    main()
