import pytest

import helpers


def test_default_is_one(monkeypatch):
    monkeypatch.delenv("ARMS_TIME_SCALE", raising=False)
    assert helpers.time_scale() == 1.0
    assert helpers.scaled(110) == 110


def test_parses_a_float(monkeypatch):
    monkeypatch.setenv("ARMS_TIME_SCALE", "3")
    assert helpers.time_scale() == 3.0
    assert helpers.scaled(20) == 60


@pytest.mark.parametrize("value", ["0.5", "0", "-2", "abc", "nan", "inf", ""])
def test_rejects_bad_values(monkeypatch, value):
    monkeypatch.setenv("ARMS_TIME_SCALE", value)
    with pytest.raises(ValueError, match="ARMS_TIME_SCALE"):
        helpers.time_scale()
