#!/usr/bin/env python3
"""Run P-02.2 on the G1 left arm through the package's normal MoveGroup dataflow.

Five distinct goals (three joint goals and two position-only IK goals), followed by a collision refusal and a
limits refusal. Native request/execution identities and measured arrivals determine PASS. This package records
simulation only; it does not contain a hardware adapter.
"""
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import platform
import re
import shutil
import sys
import time
from datetime import datetime, timezone
import uuid
from functools import lru_cache

import numpy as np
import yaml

JOINT_TOLERANCE = 0.02
POSITION_TOLERANCE = 0.01
STILL_TOLERANCE = 0.004
FEEDBACK_MAX_AGE = 0.5
GOAL_NAMES = ["home", "safe", "forward", "outward", "raised"]
JOINT_NAMES = (
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
)
STATIC_BOXES = [
    ("torso_keepout", [-0.005, -0.13, -0.08], [0.10, 0.12, 0.16]),
    ("right_shoulder_keepout", [0.0, -0.21, 0.0], [0.08, 0.08, 0.14]),
]


def finite_vector(value, length):
    try:
        return (isinstance(value, (list, tuple)) and len(value) == length
                and all(not isinstance(x, bool) and math.isfinite(float(x)) for x in value))
    except (TypeError, ValueError):
        return False


@lru_cache(maxsize=1)
def fk_model():
    from dora_moveit.description.arm import load_arm_description
    from dora_moveit.description.legacy import to_robot_config
    from dora_moveit.ik_solver.advanced_ik_solver import ForwardKinematics

    return ForwardKinematics(to_robot_config(load_arm_description(
        Path(__file__).resolve().parent.parent / "arms/g1.arm.yaml")))


def state_from_event(event):
    """Decode the complete contract packet; never combine a new stamp with cached MoveGroup joints."""
    from dora_moveit.controller.messages import ContractError, decode_state, order_by_description

    try:
        state = decode_state(json.dumps(event["payload"], allow_nan=False).encode())
        positions = order_by_description(state.chains, {"main": JOINT_NAMES})["main"].tolist()
        age = event["received_wall"] - state.stamp
        if not math.isfinite(age) or not -0.05 <= age <= FEEDBACK_MAX_AGE:
            return None
        source = getattr(state, "source", None)
        return {"seq": event["seq"], "stamp": state.stamp, "received_wall": event["received_wall"],
                "received_monotonic": event["received_monotonic"], "positions": positions,
                "source": ({"seq": source.seq, "stamp_mono_ns": source.stamp_mono_ns,
                            "source_instance": source.source_instance, "boot_id": source.boot_id}
                           if source is not None else None),
                "tcp": np.asarray(fk_model().compute_fk(np.asarray(positions))[0], dtype=float).tolist()}
    except (ContractError, KeyError, TypeError, ValueError):
        return None


def stationary_observation_passed(case):
    observation = case.get("observation") or {}
    start, end = observation.get("start_monotonic"), observation.get("end_monotonic")
    baseline = observation.get("start_positions")
    if not (isinstance(start, (int, float)) and isinstance(end, (int, float))
            and math.isfinite(start) and math.isfinite(end) and end - start >= 0.29
            and finite_vector(baseline, 7) and observation.get("stopped") is False):
        return False
    if any(e["port"] == "stop" and start <= e.get("received_monotonic", -1) <= end
           for e in case.get("events", [])):
        return False
    samples = [state_from_event(e) for e in case.get("events", [])
               if e["port"] == "arm_joint_state" and start <= e.get("received_monotonic", -1) <= end]
    samples = [s for s in samples if s is not None]
    stamped = [s["source"] is not None for s in samples]
    if any(stamped) and not all(stamped):
        return False
    progressing, previous, identity = [], None, None
    for sample in sorted(samples, key=lambda s: s["received_monotonic"]):
        source = sample["source"]
        if source is not None:
            current_identity = (source["source_instance"], source["boot_id"])
            if identity is not None and identity != current_identity:
                return False
            identity = current_identity
            current = (source["seq"], source["stamp_mono_ns"] / 1e9)
        else:
            current = (sample["stamp"], sample["stamp"])
        if previous is not None:
            if current == previous:
                continue  # a republished packet does not prove another measurement
            if current[0] <= previous[0] or current[1] <= previous[1] or current[1] - previous[1] > 0.1:
                return False
        progressing.append((sample, current[1]))
        previous = current
    if len(progressing) < 3 or progressing[-1][1] - progressing[0][1] < end - start - 0.2:
        return False
    times = [sample["received_monotonic"] for sample, _ in progressing]
    gaps = np.diff([start, *times, end])
    if float(np.max(gaps)) > 0.1:
        return False
    peak = max(float(np.max(np.abs(np.asarray(s["positions"]) - baseline))) for s in samples)
    return peak <= STILL_TOLERANCE


def validate_render_identity(flow_dir, description, model):
    """Bind the evidence scope to the renderer's actual adapter, model and generated graph."""
    flow_dir, description, model = Path(flow_dir), Path(description).resolve(), Path(model).resolve()
    record_path = flow_dir / "render.json"
    record = json.loads(record_path.read_text())
    adapter = record.get("adapter", {})
    if (adapter.get("kind"), adapter.get("name"), adapter.get("mode")) != ("sim", "g1_sim", "setpoint"):
        raise ValueError("simulation acceptance requires the actual adapter g1_sim, kind sim, mode setpoint")
    if (record.get("backbone") != "full" or record.get("planner") != "ompl"
            or Path(record.get("arm", {}).get("description", "")).resolve() != description
            or Path(record.get("env", {}).get("arm", {}).get("MODEL_NAME", "")).resolve() != model):
        raise ValueError("rendered arm/model/planner identity does not match G1 simulation acceptance")
    name = record.get("name", "")
    if not name or Path(name).name != name:
        raise ValueError("invalid rendered flow name")
    flow_file = flow_dir / f"{name}.gen.yml"
    flow = yaml.safe_load(flow_file.read_text())
    nodes = {node["id"]: node for node in flow["nodes"]}
    arm = nodes.get("arm", {})
    if (arm.get("args", "").split() != ["-m", "dora_mujoco.main"]
            or Path(arm.get("env", {}).get("MODEL_NAME", "")).resolve() != model
            or Path(arm.get("env", {}).get("ROBOT_DESCRIPTION", "")).resolve() != description):
        raise ValueError("generated graph does not run the certified MuJoCo arm/model")
    return {**record, "dataflow_sha256": hashlib.sha256(flow_file.read_bytes()).hexdigest(),
            "render_record_sha256": hashlib.sha256(record_path.read_bytes()).hexdigest()}


def case_passed(case):
    """Judge evidence, not a process exit code or an app's optimistic outcome label."""
    kind, rid = case.get("kind"), case.get("request_id")
    events = case.get("events", [])
    matching = [e for e in events if e.get("payload", {}).get("request_id") == rid]
    if kind in ("joint", "pose"):
        if (case.get("outcome") != "SUCCEEDED" or case.get("preconfirmed") is not True
                or type(rid) is not int):
            return False
        accepted = [e for e in matching if e["port"] == "accepted"]
        paths = [e for e in matching if e["port"] == "trajectory"]
        running = [e for e in matching if e["port"] == "execution_status"
                   and e["payload"].get("state") == "running"]
        done = [e for e in matching if e["port"] == "execution_status"
                and e["payload"].get("state") == "succeeded" and e["payload"].get("success") is True
                and e["payload"].get("is_executing") is False]
        if not (accepted and paths and running and done):
            return False
        final = done[-1]
        own_running = [e for e in running if e["payload"].get("id") == final["payload"].get("id")
                       and e["payload"].get("id") is not None and accepted[0]["seq"] < e["seq"] < final["seq"]]
        arrival = case.get("arrival") or {}
        target, measured = paths[-1]["payload"].get("last_point"), arrival.get("positions")
        if not (own_running and finite_vector(target, 7) and finite_vector(measured, 7)
                and arrival.get("seq", -1) > final["seq"]):
            return False
        raw = next((e for e in events if e["port"] == "arm_joint_state" and e["seq"] == arrival.get("seq")), None)
        measured_state = state_from_event(raw) if raw is not None else None
        if (measured_state is None or arrival.get("stamp") != measured_state["stamp"]
                or arrival.get("received_wall") != measured_state["received_wall"]
                or not np.allclose(measured, measured_state["positions"], atol=1e-12, rtol=0)):
            return False
        if np.max(np.abs(np.asarray(measured) - np.asarray(target))) > JOINT_TOLERANCE:
            return False
        if kind == "joint":
            requested = case.get("source_joints")
            if (not finite_vector(requested, 7)
                    or np.max(np.abs(np.asarray(measured) - np.asarray(requested))) > JOINT_TOLERANCE):
                return False
        if kind == "pose":
            position, tcp = case.get("requested_position"), arrival.get("tcp")
            if not (finite_vector(position, 3) and finite_vector(tcp, 3)):
                return False
            if np.linalg.norm(np.asarray(position) - np.asarray(tcp)) > POSITION_TOLERANCE:
                return False
            if not np.allclose(tcp, measured_state["tcp"], atol=1e-9, rtol=0):
                return False
            ik_requests = [e for e in events if e["port"] == "ik_request" and e["seq"] < accepted[0]["seq"]
                           and finite_vector(e["payload"].get("position"), 3)
                           and np.allclose(e["payload"]["position"], position, atol=1e-9, rtol=0)]
            ik_statuses = [e for e in events if e["port"] == "ik_status" and e["payload"].get("success") is True
                           and e["seq"] < accepted[0]["seq"]]
            ik_solutions = [e for e in events if e["port"] == "ik_solution"
                            and finite_vector(e["payload"].get("joints"), 7) and e["seq"] < accepted[0]["seq"]]
            if not (ik_requests and ik_statuses and ik_solutions
                    and ik_requests[-1]["seq"] < ik_statuses[-1]["seq"] < ik_solutions[-1]["seq"]
                    and np.max(np.abs(np.asarray(ik_solutions[-1]["payload"]["joints"]) - target)) <= JOINT_TOLERANCE):
                return False
        return True
    if case.get("outcome") != "REJECTED":
        return False
    still = case.get("still_error_rad", float("inf"))
    if not math.isfinite(still) or still > STILL_TOLERANCE or not stationary_observation_passed(case):
        return False
    if kind == "collision":
        if case.get("goal_collision") is not True or case.get("start_collision") is not False:
            return False
        failed = [e for e in matching if e["port"] == "plan_status" and e["payload"].get("success") is False
                  and "goal in collision" in e["payload"].get("message", "")
                  and case.get("obstacle", "p02_collision") in e["payload"].get("message", "")]
        executed = [e for e in matching if e["port"] in ("trajectory", "execution_status")]
        return type(rid) is int and bool(failed) and not executed
    if kind == "limits":
        error = case.get("exception", {})
        q, lower, upper = (case.get(k) for k in ("invalid_joints", "lower", "upper"))
        invalid = (finite_vector(q, 7) and finite_vector(lower, 7) and finite_vector(upper, 7)
                   and any(v < lo or v > hi for v, lo, hi in zip(q, lower, upper)))
        prior = case.get("prior_request_id")
        prior_execution = case.get("prior_execution")
        contexts = [e for e in events if e["port"] == "limits_context"
                    and type(prior) is int and e["payload"].get("prior_request_id") == prior
                    and e["payload"].get("prior_execution") == prior_execution]
        def earlier_plan_only(event):
            return (event["port"] in ("trajectory", "plan_status") and bool(contexts)
                    and contexts[0]["seq"] < event["seq"]
                    and event["payload"].get("request_id") == prior
                    and event["payload"].get("execute") is False)
        def completed_heartbeat(event):
            payload = event["payload"]
            return (isinstance(prior_execution, dict) and bool(contexts)
                    and contexts[0]["seq"] < event["seq"]
                    and prior_execution.get("state") == "succeeded"
                    and prior_execution.get("success") is True
                    and prior_execution.get("is_executing") is False
                    and bool(prior_execution.get("id"))
                    and type(prior_execution.get("request_id")) is int
                    and payload.get("is_executing") is False
                    and all(payload.get(k) == prior_execution.get(k)
                            for k in ("request_id", "id", "state", "success")))
        return (invalid and case.get("new_request_sent") is False and rid is None
                and error.get("type") == "ValueError" and "outside limits" in error.get("message", "")
                and not any(e["port"] in ("accepted", "trajectory", "plan_status")
                            and not earlier_plan_only(e) for e in events)
                and not any(e["port"] == "execution_status" and not completed_heartbeat(e) for e in events))
    return False


def run_passed(cases, scope):
    positives = [c for c in cases if c.get("kind") in ("joint", "pose")]
    distinct = {tuple(c.get("source_joints", [])) for c in positives}
    pose_cases = [c for c in positives if c.get("kind") == "pose"]
    positions = [c.get("requested_position") for c in pose_cases]
    distinct_poses = (len(positions) == 2 and all(finite_vector(p, 3) for p in positions)
                      and np.linalg.norm(np.asarray(positions[0]) - positions[1]) > 1e-4)
    return (scope == "sim" and len(cases) == 7 and len(positives) == len(distinct) == 5 and distinct_poses
            and sum(c.get("kind") == "joint" for c in positives) == 3
            and len({c.get("goal_id") for c in cases}) == 7
            and sum(c.get("kind") == "collision" for c in cases) == 1
            and sum(c.get("kind") == "limits" for c in cases) == 1
            and all(case_passed(c) for c in cases))


def decode(value):
    return json.loads(bytes(value.to_pylist()).decode("utf-8"))


def atomic_json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


class Evidence:
    def __init__(self, root, scope, description, package, identity):
        self.run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:8]
        self.path = root / self.run_id
        self.path.mkdir(parents=True, exist_ok=False)
        self.scope, self.cases, self.active, self.seq = scope, [], None, 0
        self.latest_state = None
        self.events_file = (self.path / "events.jsonl").open("w")
        self.joints_file = (self.path / "joint_states.jsonl").open("w")
        inputs = self.path / "inputs"
        inputs.mkdir()
        shutil.copy2(description, inputs / "g1.arm.yaml")
        shutil.copy2(package / "dora_moveit_package.yaml", inputs / "dora_moveit_package.yaml")
        shutil.copy2(Path.cwd() / "render.json", inputs / "render.json")
        shutil.copy2(Path.cwd() / f"{identity['name']}.gen.yml", inputs / "flow.gen.yml")
        requirements = (package.parent / "requirements.txt").read_text()
        pin = re.search(r"dora-moveit @ git\+[^@]+@([0-9a-f]{40})", requirements)
        self.manifest = {
            "run_id": self.run_id, "evidence_schema": 1, "validation_scope": scope,
            "started_utc": datetime.now(timezone.utc).isoformat(),
            "robot": "G1 29DoF left arm", "arm_dof": 7, "base_frame": "g1_left_shoulder",
            "model_revision": "g1_29dof_rev_1_0", "model_sha256": hashlib.sha256((package / "sim/g1.xml").read_bytes()).hexdigest(),
            "description_sha256": hashlib.sha256(description.read_bytes()).hexdigest(),
            "declared_core_commit": pin.group(1) if pin else None,
            "versions": {name: importlib.metadata.version(name) for name in
                         ("dora-moveit", "dora-mujoco", "dora-rs", "dora-rs-cli", "mujoco")},
            "platform": platform.platform(), "command": sys.argv,
            "joint_tolerance_rad": JOINT_TOLERANCE, "position_tolerance_m": POSITION_TOLERANCE,
            "static_boxes": STATIC_BOXES,
            "render_identity": {k: identity[k] for k in
                                ("adapter", "app", "render_id", "dataflow_sha256", "render_record_sha256")},
        }
        atomic_json(self.path / "manifest.json", self.manifest)
        atomic_json(self.path / "summary.json", {"run_id": self.run_id, "complete": False, "passed": False})

    def emit(self, port, payload):
        self.seq += 1
        event = {"seq": self.seq, "received_wall": time.time(), "goal_id": self.active.get("goal_id") if self.active else None,
                 "received_monotonic": time.monotonic(), "port": port, "payload": payload}
        self.events_file.write(json.dumps(event, allow_nan=False) + "\n")
        self.events_file.flush()
        if self.active is not None:
            self.active["events"].append(event)
        return event

    def start(self, goal_id, kind, **fields):
        case = {"goal_id": goal_id, "kind": kind, "outcome": "INCOMPLETE", "request_id": None,
                "events": [], **fields}
        self.cases.append(case)
        self.active = case
        self.emit("received", {"goal_id": goal_id, "kind": kind})
        return case

    def attach(self, group, chain):
        handle = group.handle_event

        def watch(event):
            handle(event)
            if event.get("type") == "STOP":
                self.emit("stop", {})
            if event.get("type") != "INPUT":
                return
            port = event["id"]
            if port == "trajectory":
                values = event["value"].to_numpy()
                payload = {"request_id": (event.get("metadata") or {}).get("request_id"),
                           "execute": (event.get("metadata") or {}).get("execute"),
                           "last_point": values.reshape(-1, 7)[-1].astype(float).tolist()}
            elif port == "ik_solution":
                payload = {"joints": event["value"].to_numpy().astype(float).tolist()}
            elif port in ("execution_status", "plan_status", "ik_status", "command_result", "gate_status", "arm_joint_state"):
                payload = decode(event["value"])
            else:
                return
            record = self.emit(port, payload)
            if port == "arm_joint_state":
                measured = state_from_event(record)
                if measured is not None:
                    self.latest_state = measured
                else:
                    self.emit("invalid_feedback", {"reason": "contract validation or freshness check failed"})
                self.joints_file.write(json.dumps(record, allow_nan=False) + "\n")
                self.joints_file.flush()

        group.handle_event = watch

    def finish(self, error=None):
        summary_cases = []
        for case in self.cases:
            summary_cases.append({**{k: v for k, v in case.items() if k != "events"},
                                  "event_count": len(case["events"]), "passed": case_passed(case)})
        passed = error is None and run_passed(self.cases, self.scope)
        summary = {"run_id": self.run_id, "validation_scope": self.scope, "complete": len(self.cases) == 7 and error is None,
                   "passed": passed, "error": error, "cases": summary_cases,
                   "successes": sum(c["passed"] and c["kind"] in ("joint", "pose") for c in summary_cases),
                   "rejections": sum(c["passed"] and c["kind"] in ("collision", "limits") for c in summary_cases)}
        atomic_json(self.path / "summary.json", summary)
        self.manifest["ended_utc"] = datetime.now(timezone.utc).isoformat()
        atomic_json(self.path / "manifest.json", self.manifest)
        self.events_file.close()
        self.joints_file.close()
        print(f"[g1_acceptance] evidence: {self.path}", flush=True)
        print(f"[g1_acceptance] {'PASS' if passed else 'FAILED'}: {summary['successes']}/5 goals, "
              f"{summary['rejections']}/2 rejections", flush=True)
        return passed


def box_object(name, position, size):
    from dora_moveit.collision_detection.collision_lib import CollisionObject, CollisionObjectType

    return CollisionObject(name, CollisionObjectType.BOX, np.asarray(position), np.asarray(size))


def wait_for_motion(group, evidence, case, timeout=60.0):
    group.begin_motion_async()
    case["request_id"] = group._last_request_id  # pinned core's request identity, as in its native status messages
    evidence.emit("accepted", {"request_id": case["request_id"]})
    deadline = time.monotonic() + timeout
    while not group.is_stopped and time.monotonic() < deadline:
        group._poll_events(timeout=0.05)
        planned = group.plan_result()
        if planned is not None and not planned[0]:
            return False
        done = group.execution_result()
        if done is not None:
            return bool(done)
    group.stop()
    raise RuntimeError("Dora stopped or the motion timed out")


def positive_goal(group, evidence, chain, model, objects, name, index):
    source_q = list(chain.named_poses[name])
    kind = "joint" if index < 3 else "pose"
    case = evidence.start(f"p{index + 1}-{name}", kind, source_joints=source_q, preconfirmed=False)
    if kind == "pose":
        position, _ = group.compute_fk(source_q)
        case["requested_position"] = np.asarray(position, dtype=float).tolist()
        evidence.emit("ik_request", {"position": case["requested_position"]})
        solution = group.compute_ik(case["requested_position"])
        if solution is None:
            raise RuntimeError(f"preconfirmation IK failed for {name}")
        target = np.asarray(solution, dtype=float).tolist()
    else:
        target = source_q
    if model.first_collision(np.asarray(target), objects) is not None:
        raise RuntimeError(f"preconfirmation collision for {name}")
    ok, _ = group.plan(target, timeout=10.0)
    if not ok:
        raise RuntimeError(f"preconfirmation plan failed for {name}")
    case["preconfirmed"] = True
    evidence.emit("preconfirmed", {"target_joints": target, "execute": False})
    group.set_joint_value_target(target)
    success = wait_for_motion(group, evidence, case)
    terminal_seq = evidence.seq
    group._poll_until(lambda: evidence.latest_state is not None and evidence.latest_state["seq"] > terminal_seq,
                      timeout=1.0)
    case["arrival"] = evidence.latest_state
    case["outcome"] = "SUCCEEDED" if success else "FAILED"
    if not case_passed(case):
        raise RuntimeError(f"goal {name} lacks current execution/progress/measured-arrival evidence")
    print(f"[g1_acceptance] step {index + 1} {name}: ok", flush=True)
    evidence.active = None


def observe_stationary(group, evidence, case, initial, duration=0.3):
    start = time.monotonic()
    case["observation"] = {"start_monotonic": start, "end_monotonic": start,
                           "start_positions": np.asarray(initial).tolist(), "stopped": False}
    peak, previous_seq = 0.0, evidence.seq
    try:
        while time.monotonic() - start < duration:
            if group.is_stopped:
                case["observation"]["stopped"] = True
                raise RuntimeError("Dora stopped during refusal observation")
            group._poll_events(timeout=min(0.05, max(0.001, duration - (time.monotonic() - start))))
            state = evidence.latest_state
            if state is not None and state["seq"] > previous_seq:
                previous_seq = state["seq"]
                peak = max(peak, float(np.max(np.abs(np.asarray(state["positions"]) - initial))))
        if group.is_stopped:
            case["observation"]["stopped"] = True
            raise RuntimeError("Dora stopped during refusal observation")
    finally:
        case["observation"]["end_monotonic"] = time.monotonic()
    return peak


def confirm_scene_recovery(group, target, obstacle, timeout=5.0):
    """The scene command ACK precedes the planner's asynchronous scene update."""
    deadline = time.monotonic() + timeout
    while not group.is_stopped and time.monotonic() < deadline:
        ok, _ = group.plan(target, timeout=min(2.0, deadline - time.monotonic()))
        if ok:
            return
        if "goal in collision" not in group._plan_message or obstacle not in group._plan_message:
            break
        group._poll_events(timeout=0.05)
    raise RuntimeError("planning did not recover after the collision obstacle was removed")


def negative_collision(group, evidence, chain, model, scene, objects):
    current = np.asarray(group.get_current_joint_values())
    fixture = None
    for name in GOAL_NAMES:
        q = np.asarray(chain.named_poses[name])
        center, _ = group.compute_fk(q.tolist())
        box = box_object("p02_collision", center, [0.04] * 3)
        if model.first_collision(q, objects + [box]) and model.first_collision(current, objects + [box]) is None:
            fixture = (q, box)
            break
    if fixture is None:
        raise RuntimeError("no collision fixture separates the measured start from a reachable target")
    target, box = fixture
    case = evidence.start("n1-collision", "collision", obstacle=box.name, goal_collision=True, start_collision=False,
                          obstacle_position=box.pose.tolist(), obstacle_size=box.dimensions.tolist(), target_joints=target.tolist())
    if not scene.add_box(box.name, box.pose.tolist(), box.dimensions.tolist()):
        raise RuntimeError("collision scene update was not acknowledged")
    try:
        # A non-executing probe proves the planner has consumed the scene update before the real negative request.
        visible = False
        for _ in range(3):
            group.plan(target.tolist(), timeout=10.0)
            if "goal in collision" in group._plan_message and box.name in group._plan_message:
                visible = True
                break
        if not visible:
            raise RuntimeError("planner did not confirm the collision fixture")
        group.set_joint_value_target(target.tolist())
        success = wait_for_motion(group, evidence, case)
        case["still_error_rad"] = observe_stationary(group, evidence, case, current)
        case["outcome"] = "FAILED" if success else "REJECTED"
        if not case_passed(case):
            raise RuntimeError("collision negative was not specifically rejected before execution")
        print("[g1_acceptance] collision: REJECTED, no matching execution", flush=True)
    finally:
        # In the pinned core the scene command consumes "name"; its convenience remover sends "object_name".
        if not scene._send_command({"action": "remove", "name": box.name}):
            raise RuntimeError("collision obstacle removal was not acknowledged")
        evidence.active = None
    confirm_scene_recovery(group, target.tolist(), box.name)


def negative_limits(group, evidence, chain):
    current = np.asarray(group.get_current_joint_values())
    bad = list(chain.named_poses["home"])
    bad[0] = chain.joints[0].upper + 0.05
    previous = group._last_request_id
    completed = [e for c in evidence.cases if c.get("kind") in ("joint", "pose") for e in c["events"]
                 if e["port"] == "execution_status" and e["payload"].get("state") == "succeeded"
                 and e["payload"].get("success") is True and e["payload"].get("is_executing") is False
                 and e["payload"].get("request_id") == c.get("request_id")]
    prior_execution = ({k: completed[-1]["payload"].get(k) for k in
                        ("request_id", "id", "state", "success", "is_executing")} if completed else None)
    case = evidence.start("n2-limits", "limits", invalid_joints=bad,
                          lower=[j.lower for j in chain.joints], upper=[j.upper for j in chain.joints],
                          prior_request_id=previous, prior_execution=prior_execution)
    evidence.emit("limits_context", {"prior_request_id": previous, "prior_execution": prior_execution})
    try:
        group.begin_motion_async(bad)
    except ValueError as error:
        case["exception"] = {"type": type(error).__name__, "message": str(error)}
        evidence.emit("refused", case["exception"])
    else:
        group.stop()
        raise RuntimeError("out-of-limits goal was not refused")
    case["new_request_sent"] = group._last_request_id != previous
    case["still_error_rad"] = observe_stationary(group, evidence, case, current)
    case["outcome"] = "REJECTED"
    if not case_passed(case):
        raise RuntimeError("limits negative lacks refusal/no-motion evidence")
    print("[g1_acceptance] limits: REJECTED, no request sent", flush=True)
    evidence.active = None


def main():
    from dora_moveit.collision_detection.arm_model import ArmCollisionModel
    from dora_moveit.description.arm import load_arm_description
    from dora_moveit.description.legacy import to_robot_config
    from dora_moveit.workflow.move_group import MoveGroup

    package = Path(__file__).resolve().parent.parent
    description = Path(os.environ["ROBOT_DESCRIPTION"])
    desc = load_arm_description(description)
    chain = desc.chains[0]
    if desc.name != "g1" or len(desc.chains) != 1 or len(chain.joints) != 7:
        raise ValueError("this acceptance app requires the G1 seven-joint left-arm description")
    scope = os.environ.get("APP_VALIDATION_SCOPE", "sim")
    if scope != "sim":
        raise ValueError("this package can record simulation acceptance only")
    identity = validate_render_identity(Path.cwd(), description, package / "sim/g1.xml")
    evidence = Evidence(Path(os.environ.get("APP_EVIDENCE_DIR") or "evidence"), scope, description, package, identity)
    atomic_json(evidence.path / "inputs" / "goals.json", {name: list(chain.named_poses[name]) for name in GOAL_NAMES})
    group, error = None, None
    try:
        group = MoveGroup(chain.name)
        evidence.attach(group, chain)
        scene = group.get_planning_scene_interface()
        objects = []
        for name, position, size in STATIC_BOXES:
            if not scene.add_box(name, position, size):
                raise RuntimeError(f"planning-scene update failed: {name}")
            objects.append(box_object(name, position, size))
        model = ArmCollisionModel.from_config(to_robot_config(desc))
        for index, name in enumerate(GOAL_NAMES):
            positive_goal(group, evidence, chain, model, objects, name, index)
        negative_collision(group, evidence, chain, model, scene, objects)
        negative_limits(group, evidence, chain)
    except (Exception, KeyboardInterrupt) as exception:
        error = f"{type(exception).__name__}: {exception}"
        evidence.emit("error", {"reason": error})
        print(f"[g1_acceptance] FAILED: {error}", flush=True)
        if group is not None:
            group.stop()
    finally:
        passed = evidence.finish(error)
        if group is not None:
            group.shutdown()
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
