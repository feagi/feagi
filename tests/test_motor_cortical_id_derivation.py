"""Test motor and sensory cortical ID derivation from device registrations."""

import pytest

frpl = pytest.importorskip("feagi_python_ffi", reason="feagi_python_ffi required")


@pytest.mark.skipif(
    not hasattr(frpl.connector_core.ConnectorAgent, "get_sensory_cortical_ids_for_verification"),
    reason="ConnectorAgent.get_sensory_cortical_ids_for_verification not available (upgrade feagi-python-ffi)",
)
def test_get_sensory_cortical_ids_for_verification_digital_gpio() -> None:
    """ConnectorAgent derives sensory cortical IDs matching FEAGI auto-create."""
    agent = frpl.connector_core.ConnectorAgent()
    agent.sensor_DigitalGPIO_register(group=0, number_channels=2)
    agent.sensor_DigitalGPIO_register(group=1, number_channels=2)

    ids = agent.get_sensory_cortical_ids_for_verification()
    assert isinstance(ids, list)
    assert len(ids) >= 2
    for cid in ids:
        assert isinstance(cid, str)
        assert len(cid) > 0
