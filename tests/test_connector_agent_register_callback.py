"""Rust ConnectorAgent exposes `register_callback` used by brain_output motors."""

import pytest

feagi_python_ffi = pytest.importorskip("feagi_python_ffi")


def test_connector_agent_exposes_register_callback() -> None:
    """Fails on older wheels; required for RotaryMotor/ServoMotor brain_output wiring."""
    agent_cls = feagi_python_ffi.connector_core.ConnectorAgent
    assert hasattr(
        agent_cls, "register_callback"
    ), "ConnectorAgent.register_callback missing (upgrade feagi-python-ffi)"

    agent = agent_cls()
    assert callable(getattr(agent, "register_callback"))


def test_motor_cortical_unit_enum_names() -> None:
    """Motor outputs use genomic.MotorCorticalUnit variants (not legacy MotorCorticalType)."""
    import feagi_python_ffi

    MotorCorticalUnit = feagi_python_ffi.data_structures.genomic.MotorCorticalUnit

    assert hasattr(MotorCorticalUnit, "RotaryMotor")
    assert hasattr(MotorCorticalUnit, "PositionalServo")
