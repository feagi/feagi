"""Unit tests for SmartImu brain_input wiring."""

from __future__ import annotations

import pytest

pytest.importorskip("feagi_python_ffi")

import feagi.pns
from feagi.pns.brain_input import BrainInput
from feagi.pns.inputs.smart_imu import SmartImu, _normalize_quaternion_xyzw
from feagi.pns.session import SENSOR, Session


@pytest.mark.parametrize(
    ("xyzw", "expected_wxyz"),
    [
        ((0.0, 0.0, 0.0, 1.0), (1.0, 0.0, 0.0, 0.0)),
        ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0)),
    ],
)
def test_normalize_quaternion_xyzw(
    xyzw: tuple[float, float, float, float],
    expected_wxyz: tuple[float, float, float, float],
) -> None:
    x, y, z, w = xyzw
    got = _normalize_quaternion_xyzw(x, y, z, w)
    assert got is not None
    assert got == pytest.approx(expected_wxyz)


def test_normalize_quaternion_rejects_zero_norm() -> None:
    assert _normalize_quaternion_xyzw(0.0, 0.0, 0.0, 0.0) is None


@pytest.fixture
def session(monkeypatch: pytest.MonkeyPatch) -> Session:
    """``SmartImu.register`` on a ``brain_input`` of its own."""
    own = Session()
    monkeypatch.setattr(feagi.pns, "brain_input", BrainInput(own))
    return own


def _spec(session: Session, group: int):
    return session.unit((SENSOR, "SmartImu", group))


def test_smart_imu_register_adds_the_unit(session: Session) -> None:
    SmartImu.register(group_id=7, channel_index=0)
    assert _spec(session, 7).channels == 1


@pytest.mark.parametrize("order", [(2,), (0, 2), (2, 0)])
def test_smart_imu_keeps_the_highest_channel(session: Session, order: tuple) -> None:
    for channel in order:
        SmartImu.register(group_id=3, channel_index=channel)
    assert _spec(session, 3).channels == 3


def test_while_connected_a_covered_channel_is_taken_and_a_new_one_refused(session: Session) -> None:
    SmartImu.register(group_id=3, channel_index=2)
    session._agent = object()  # Registered with FEAGI

    SmartImu.register(group_id=3, channel_index=0)
    with pytest.raises(RuntimeError):
        SmartImu.register(group_id=3, channel_index=3)
    assert _spec(session, 3).channels == 3
