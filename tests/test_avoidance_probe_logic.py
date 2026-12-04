"""The avoidance probe must not pass when its own motion never reached ``running`` (no dora needed)."""
import importlib.util
import json

from helpers import REPO


def load_app():
    spec = importlib.util.spec_from_file_location("gen72_avoidance_app", REPO / "gen72" / "apps" / "avoidance.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Raw:
    def __init__(self, obj):
        self._b = json.dumps(obj).encode()

    def to_pylist(self):
        return list(self._b)


class StubGroup:
    """go(wait=False) is accepted but its plan fails: the only execution_status seen is an earlier, finished one."""

    def __init__(self):
        self.handle_event = lambda event: None
        self.calls = []

    def _poll_until(self, cond, timeout, poll_interval=0.05):
        return cond()

    def get_current_joint_values(self):
        return [0.0] * 7

    def go(self, goal=None, wait=True, timeout=30.0):
        self.calls.append(("go", wait))
        if not wait:
            self.handle_event({"type": "INPUT", "id": "execution_status",
                               "value": Raw({"id": "exec-1", "state": "succeeded"})})
            return True
        return False

    def stop(self, *a, **k):
        return True

    def estop(self, *a, **k):
        pass

    def release(self, *a, **k):
        return True


def test_never_running_is_not_a_pass(capsys):
    app = load_app()
    passed, result = app.stop_probe(StubGroup(), [0.0] * 7)
    assert passed is False
    assert result["final_state"] == "never_running"
    assert "[APP_PROBE] FAIL" in capsys.readouterr().out


def test_stop_final_state():
    f = load_app().stop_final_state
    assert f(None, {"id": "exec-1", "state": "succeeded"}) == "never_running"
    assert f("exec-2", {"id": "exec-1", "state": "succeeded"}) == "running"
    assert f("exec-2", {"id": "exec-2", "state": "running"}) == "running"
    assert f("exec-2", {"id": "exec-2", "state": "stopped"}) == "stopped"


class RunningGroup(StubGroup):
    """The probe's motion reaches ``running``; ``stop()`` ends that execution in ``after_stop``."""

    def __init__(self, after_stop):
        super().__init__()
        self.after_stop = after_stop
        self.latched = False

    def _emit(self, id, value):
        self.handle_event({"type": "INPUT", "id": id, "value": Raw(value)})

    def _poll_until(self, cond, timeout, poll_interval=0.05):
        self._emit("arm_joint_state", {})  # the probe reads the joints through get_current_joint_values()
        self._emit("gate_status", {"latched": self.latched})
        return cond()

    def go(self, goal=None, wait=True, timeout=30.0):
        if not wait:
            self._emit("execution_status", {"id": "exec-1", "state": "running"})
            return True
        return not self.latched

    def stop(self, *a, **k):
        self._emit("execution_status", {"id": "exec-1", "state": self.after_stop})
        return True

    def estop(self, *a, **k):
        self.latched = True

    def release(self, *a, **k):
        self.latched = False
        return True


def test_probe_passes_only_when_its_execution_was_stopped(capsys):
    app = load_app()
    passed, result = app.stop_probe(RunningGroup("stopped"), [0.0] * 7)
    assert result["final_state"] == "stopped" and passed is True, result


def test_probe_does_not_pass_when_the_motion_finished_by_itself(capsys):
    app = load_app()
    passed, result = app.stop_probe(RunningGroup("succeeded"), [0.0] * 7)
    assert result["final_state"] == "succeeded"
    assert passed is False
