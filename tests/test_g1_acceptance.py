"""Acceptance rejects stale, malformed, non-IK and falsely labelled evidence."""
import copy
import importlib.util
import io
import json
import subprocess
import time

import mujoco
import pytest

from helpers import REPO, clean_env, render_exe

NAMES = [
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
]


def app():
    path = REPO / "g1" / "apps" / "acceptance.py"
    spec = importlib.util.spec_from_file_location("g1_acceptance", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def reference_tcp(q):
    model = mujoco.MjModel.from_xml_path(str(REPO / "g1/sim/g1.xml"))
    data = mujoco.MjData(model)
    data.qpos[:] = q
    mujoco.mj_forward(model, data)
    return data.site_xpos[model.site("g1_tcp").id].tolist()


def sample(seq, q, mono=1.0):
    wall = 99.0 + mono
    return {"seq": seq, "port": "arm_joint_state", "received_wall": wall, "received_monotonic": mono,
            "payload": {"stamp": wall - 0.001, "chains": {"main": {
                "names": list(NAMES), "position": list(q), "velocity": None}}}}


def positive(goal_id="p1", request_id=11, source=0.1):
    q = [source, 0.3, 0.0, 1.0, 0.0, 0.0, 0.0]
    state = sample(8, q)
    return {
        "goal_id": goal_id, "kind": "joint", "outcome": "SUCCEEDED", "request_id": request_id,
        "source_joints": list(q), "preconfirmed": True,
        "events": [
            {"seq": 4, "port": "accepted", "payload": {"request_id": request_id}},
            {"seq": 5, "port": "trajectory", "payload": {"request_id": request_id, "last_point": list(q)}},
            {"seq": 6, "port": "execution_status", "payload": {
                "request_id": request_id, "id": "exec-a", "state": "running", "is_executing": True}},
            {"seq": 7, "port": "execution_status", "payload": {
                "request_id": request_id, "id": "exec-a", "state": "succeeded",
                "is_executing": False, "success": True}}, state,
        ],
        "arrival": {"seq": 8, "positions": list(q), "tcp": reference_tcp(q),
                    "stamp": state["payload"]["stamp"], "received_wall": state["received_wall"]},
    }


def pose_positive(goal_id="p1", request_id=11, source=0.1):
    case = positive(goal_id, request_id, source)
    case.update(kind="pose", requested_position=list(case["arrival"]["tcp"]))
    case["events"][:0] = [
        {"seq": 1, "port": "ik_request", "payload": {"position": case["requested_position"]}},
        {"seq": 2, "port": "ik_status", "payload": {"success": True}},
        {"seq": 3, "port": "ik_solution", "payload": {"joints": list(case["source_joints"])}},
    ]
    return case


def with_observation(case):
    q = [0.1, 0.3, 0.0, 1.0, 0.0, 0.0, 0.0]
    case["observation"] = {"start_monotonic": 1.0, "end_monotonic": 1.3,
                           "start_positions": list(q), "stopped": False}
    case["events"] += [sample(10 + i, q, 1.0 + i * 0.05) for i in range(7)]
    return case


def collision():
    return with_observation({
        "goal_id": "n1", "kind": "collision", "outcome": "REJECTED", "request_id": 21,
        "obstacle": "p02_collision", "goal_collision": True, "start_collision": False,
        "still_error_rad": 0.0001,
        "events": [{"seq": 1, "port": "plan_status", "payload": {
            "request_id": 21, "success": False, "message": "goal in collision: link7 vs p02_collision"}}],
    })


def limits():
    return with_observation({
        "goal_id": "n2", "kind": "limits", "outcome": "REJECTED", "request_id": None,
        "invalid_joints": [3.05, 0.3, 0.0, 1.0, 0.0, 0.0, 0.0],
        "lower": [-3.0] * 7, "upper": [3.0] * 7, "new_request_sent": False,
        "exception": {"type": "ValueError", "message": "Joint 0 value 3.050 outside limits [-3.000, 3.000]"},
        "still_error_rad": 0.0001, "events": [],
    })


def complete_cases():
    return [positive(f"p{i}", 10 + i, i * 0.1) for i in range(3)] + [
        pose_positive("p3", 13, 0.3), pose_positive("p4", 14, 0.4), collision(), limits()]


@pytest.mark.parametrize("port", ["plan_status", "trajectory"])
def test_limits_ignores_identified_prior_plan_only_reply(port):
    case = limits()
    case["prior_request_id"] = 99
    case["events"][:0] = [
        {"seq": 1, "port": "limits_context", "payload": {"prior_request_id": 99}},
        {"seq": 2, "port": port, "payload": {"request_id": 99, "execute": False}},
    ]
    assert app().case_passed(case)


@pytest.mark.parametrize("change", ["new_request", "execute", "missing_execute", "missing_context", "accepted"])
def test_limits_does_not_ignore_new_or_unproven_activity(change):
    case = limits()
    case["prior_request_id"] = 99
    context = {"seq": 1, "port": "limits_context", "payload": {"prior_request_id": 99}}
    reply = {"seq": 2, "port": "plan_status", "payload": {"request_id": 99, "execute": False}}
    if change == "new_request":
        reply["payload"]["request_id"] = 100
    elif change == "execute":
        reply["payload"]["execute"] = True
    elif change == "missing_execute":
        del reply["payload"]["execute"]
    elif change == "accepted":
        reply["port"] = "accepted"
    case["events"][:0] = ([context] if change != "missing_context" else []) + [reply]
    assert not app().case_passed(case)


@pytest.mark.parametrize("change", ["running", "new_terminal", "active_terminal"])
def test_limits_rejects_new_or_active_execution_even_without_motion(change):
    case = limits()
    old = {"request_id": 90, "id": "exec-old", "state": "succeeded", "success": True, "is_executing": False}
    case.update(prior_request_id=99, prior_execution=old)
    status = dict(old)
    if change == "running":
        status.update(request_id=100, id="exec-new", state="running", is_executing=True)
    elif change == "new_terminal":
        status.update(request_id=100, id="exec-new")
    else:
        status["is_executing"] = True
    case["events"][:0] = [
        {"seq": 1, "port": "limits_context", "payload": {"prior_request_id": 99, "prior_execution": old}},
        {"seq": 2, "port": "execution_status", "payload": status}]
    assert not app().case_passed(case)


def test_limits_allows_identified_completed_execution_heartbeat():
    case = limits()
    old = {"request_id": 90, "id": "exec-old", "state": "succeeded", "success": True, "is_executing": False}
    case.update(prior_request_id=99, prior_execution=old)
    case["events"][:0] = [
        {"seq": 1, "port": "limits_context", "payload": {"prior_request_id": 99, "prior_execution": old}},
        {"seq": 2, "port": "execution_status", "payload": dict(old)}]
    assert app().case_passed(case)


@pytest.mark.parametrize("change", ["legacy_frozen", "source_frozen", "source_regression", "boot_change", "instance_change"])
def test_stationary_window_requires_progressing_measurements(change):
    case = limits()
    for i, event in enumerate(case["events"]):
        if change == "legacy_frozen":
            event["payload"]["stamp"] = case["events"][0]["payload"]["stamp"]
        else:
            event["payload"].update(seq=i + 1, stamp_mono_ns=1_000_000_000 + i * 50_000_000,
                                    source_instance="g1-sim", boot_id="boot-a")
    if change == "source_frozen":
        for event in case["events"]:
            event["payload"].update(seq=1, stamp_mono_ns=1_000_000_000)
    elif change == "source_regression":
        case["events"][3]["payload"].update(seq=1, stamp_mono_ns=1_000_000_000)
    elif change == "boot_change":
        case["events"][3]["payload"]["boot_id"] = "boot-b"
    elif change == "instance_change":
        case["events"][3]["payload"]["source_instance"] = "another-arm"
    assert not app().case_passed(case)


def test_progressing_stamped_measurements_pass():
    case = limits()
    for i, event in enumerate(case["events"]):
        event["payload"].update(seq=i + 1, stamp_mono_ns=1_000_000_000 + i * 50_000_000,
                                source_instance="g1-sim", boot_id="boot-a")
    assert app().case_passed(case)


def test_scene_recovery_waits_for_planner_to_consume_removal():
    class Group:
        is_stopped = False
        calls = 0
        _plan_message = "goal in collision: link6 vs p02_collision"
        def plan(self, target, timeout):
            self.calls += 1
            return self.calls > 1, []
        def _poll_events(self, timeout):
            pass
    group = Group()
    app().confirm_scene_recovery(group, [0.0] * 7, "p02_collision", timeout=0.5)
    assert group.calls == 2


def test_scene_recovery_does_not_hide_unrelated_failure():
    class Group:
        is_stopped = False
        _plan_message = "planner timed out"
        def plan(self, target, timeout):
            return False, []
    with pytest.raises(RuntimeError, match="recover"):
        app().confirm_scene_recovery(Group(), [0.0] * 7, "p02_collision", timeout=0.5)


def test_complete_current_execution_and_arrival_pass():
    assert app().case_passed(positive())


@pytest.mark.parametrize("breakage", [
    "missing_running", "stale_request", "different_execution", "early_measurement", "stale_measurement",
    "wrong_arrival", "nan_arrival", "no_measurement", "wrong_requested_goal", "no_preconfirmation",
    "missing_accepted", "missing_trajectory", "missing_raw", "malformed_velocity", "extra_chain",
    "different_raw_position",
])
def test_incomplete_or_stale_execution_cannot_pass(breakage):
    case = positive()
    if breakage == "missing_running":
        case["events"].pop(2)
    elif breakage == "stale_request":
        case["events"][3]["payload"]["request_id"] = 99
    elif breakage == "different_execution":
        case["events"][3]["payload"]["id"] = "earlier-execution"
    elif breakage == "early_measurement":
        case["arrival"]["seq"] = 2
    elif breakage == "stale_measurement":
        case["arrival"]["received_wall"] = 102.0
    elif breakage == "wrong_arrival":
        case["arrival"]["positions"] = [0.4, 0.3, 0.0, 1.0, 0.0, 0.0, 0.0]
    elif breakage == "nan_arrival":
        case["arrival"]["positions"] = [float("nan")] * 7
    elif breakage == "no_measurement":
        case["arrival"] = None
    elif breakage == "wrong_requested_goal":
        case["source_joints"] = [0.8, 0.3, 0.0, 1.0, 0.0, 0.0, 0.0]
    elif breakage == "no_preconfirmation":
        case["preconfirmed"] = False
    elif breakage == "missing_accepted":
        case["events"].pop(0)
    elif breakage == "missing_trajectory":
        case["events"].pop(1)
    elif breakage == "missing_raw":
        case["events"].pop()
    elif breakage == "malformed_velocity":
        case["events"][-1]["payload"]["chains"]["main"]["velocity"] = [0.0]
    elif breakage == "extra_chain":
        case["events"][-1]["payload"]["chains"]["unexpected"] = copy.deepcopy(
            case["events"][-1]["payload"]["chains"]["main"])
    else:
        case["events"][-1]["payload"]["chains"]["main"]["position"][0] = 0.5
    assert not app().case_passed(case)


def test_pose_goal_requires_native_ik_and_measured_tcp_arrival():
    case = pose_positive()
    assert app().case_passed(case)
    bad = copy.deepcopy(case)
    bad["arrival"]["tcp"][2] -= 0.02
    assert not app().case_passed(bad)
    for missing in ("ik_request", "ik_status", "ik_solution"):
        bad = copy.deepcopy(case)
        bad["events"] = [e for e in bad["events"] if e["port"] != missing]
        assert not app().case_passed(bad), missing


def test_collision_requires_specific_refusal_and_no_execution():
    assert app().case_passed(collision())
    for change in ("timeout", "execution", "bad_scene", "moving"):
        case = collision()
        if change == "timeout":
            case["events"][0]["payload"]["message"] = "planner timed out"
        elif change == "execution":
            case["events"].append({"seq": 2, "port": "trajectory", "payload": {"request_id": 21}})
        elif change == "bad_scene":
            case["start_collision"] = True
        else:
            case["still_error_rad"] = 0.05
        assert not app().case_passed(case), change


@pytest.mark.parametrize("factory", [collision, limits])
@pytest.mark.parametrize("breakage", ["lost", "gap", "stop", "peak_motion"])
def test_negative_requires_live_stationary_feedback(factory, breakage):
    case = factory()
    if breakage == "lost":
        case["events"] = [e for e in case["events"] if e["port"] != "arm_joint_state"]
    elif breakage == "gap":
        case["events"] = [e for e in case["events"] if e["port"] != "arm_joint_state" or e["seq"] in (10, 16)]
    elif breakage == "stop":
        case["events"].append({"seq": 99, "port": "stop", "received_monotonic": 1.15, "payload": {}})
    else:
        middle = next(e for e in case["events"] if e["port"] == "arm_joint_state" and e["seq"] == 13)
        middle["payload"]["chains"]["main"]["position"][0] += 0.05
        case["still_error_rad"] = 0.0  # endpoint has returned; peak displacement still invalidates the case
    assert not app().case_passed(case)


def test_limit_rejection_is_not_an_arbitrary_exception():
    assert app().case_passed(limits())
    for change in ("wrong_exception", "sent", "valid_goal"):
        case = limits()
        if change == "wrong_exception":
            case["exception"] = {"type": "TimeoutError", "message": "timed out"}
        elif change == "sent":
            case["new_request_sent"] = True
        else:
            case["invalid_joints"] = [0.0] * 7
        assert not app().case_passed(case), change


def test_run_requires_three_joint_two_distinct_ik_goals_and_both_negatives():
    cases = complete_cases()
    assert app().run_passed(cases, "sim")
    assert not app().run_passed(cases[:-1], "sim")
    assert not app().run_passed([positive(f"p{i}", 10 + i, i * 0.1) for i in range(5)] + [collision(), limits()], "sim")
    duplicate = copy.deepcopy(cases)
    duplicate[1]["source_joints"] = duplicate[0]["source_joints"]
    assert not app().run_passed(duplicate, "sim")
    duplicate = copy.deepcopy(cases)
    last = copy.deepcopy(duplicate[3])
    last.update(goal_id="p4", request_id=14, source_joints=duplicate[4]["source_joints"])
    for event in last["events"]:
        if event["payload"].get("request_id") == 13:
            event["payload"]["request_id"] = 14
    duplicate[4] = last
    assert not app().run_passed(duplicate, "sim")
    assert not app().run_passed(cases, "real_hardware")
    assert not app().run_passed(cases, "fake")


@pytest.mark.parametrize("malformed", ["velocity", "chain"])
def test_watcher_does_not_relabel_cached_positions_with_a_rejected_packet(monkeypatch, malformed):
    import pyarrow as pa
    from dora_moveit.description.arm import load_arm_description
    from dora_moveit.workflow.move_group import MoveGroup

    module = app()
    description = REPO / "g1/arms/g1.arm.yaml"
    monkeypatch.setenv("ROBOT_DESCRIPTION", str(description))
    monkeypatch.delenv("ROBOT_CONFIG_MODULE", raising=False)
    now = time.time()
    good = sample(1, [0.1, 0.3, 0.0, 1.0, 0.0, 0.0, 0.0])["payload"]
    good["stamp"] = now

    def event(payload):
        return {"type": "INPUT", "id": "arm_joint_state",
                "value": pa.array(list(json.dumps(payload).encode()), type=pa.uint8())}

    class Node:
        def __init__(self):
            self.first = True

        def next(self, timeout=None):
            if self.first:
                self.first = False
                return event(good)
            return None

    group = MoveGroup("main", node=Node())
    evidence = module.Evidence.__new__(module.Evidence)
    evidence.seq, evidence.active, evidence.latest_state = 0, None, None
    evidence.events_file, evidence.joints_file = io.StringIO(), io.StringIO()
    evidence.attach(group, load_arm_description(description).chains[0])
    group.handle_event(event(good))
    before = copy.deepcopy(evidence.latest_state)
    bad = copy.deepcopy(good)
    bad["stamp"] += 0.001
    bad["chains"]["main"]["position"][0] = 0.2
    if malformed == "velocity":
        bad["chains"]["main"]["velocity"] = [0.0]
    else:
        bad["chains"]["extra"] = copy.deepcopy(bad["chains"]["main"])
    group.handle_event(event(bad))
    assert evidence.latest_state == before


@pytest.mark.parametrize("adapter", ["g1_fake", "g1_sim"])
def test_scope_is_bound_to_actual_rendered_adapter(adapter, tmp_path):
    workspace = tmp_path / "ws"
    proc = subprocess.run([render_exe(), "--package", str(REPO / "g1"), "--workspace", str(workspace),
                           "--adapter", adapter, "--app", "acceptance", "--planner", "ompl", "--name", "identity"],
                          env=clean_env(), capture_output=True, text=True, timeout=30)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    checker = getattr(app(), "validate_render_identity", None)
    assert callable(checker), "acceptance must inspect actual renderer metadata before labelling a run sim"
    args = (workspace / "flows/identity", REPO / "g1/arms/g1.arm.yaml", REPO / "g1/sim/g1.xml")
    if adapter == "g1_fake":
        with pytest.raises(ValueError):
            checker(*args)
    else:
        assert checker(*args)["adapter"]["kind"] == "sim"
