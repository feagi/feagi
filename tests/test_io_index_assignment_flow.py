"""The UUID agent flow: poll assignments, apply them, acknowledge; legacy agents skip it."""

import json

import pytest

from feagi.pns.client import FeagiAgentClient


class _FakeRustClient:
    def __init__(self, assignments_json, refusal=None):
        self._assignments = assignments_json
        self._refusal = refusal
        self.acknowledged = 0

    def get_io_assignments(self):
        return self._assignments

    def get_configuration_refusal(self):
        return self._refusal

    def acknowledge_io_assignments(self):
        self.acknowledged += 1


class _FakeConnector:
    def __init__(self):
        self.applied = []

    def apply_io_index_assignments(self, text):
        self.applied.append(text)


def _client(rust, *, uuid_agent=True):
    client = FeagiAgentClient.__new__(FeagiAgentClient)
    client._client = rust
    client._connected = True
    client._io_index_assignment = uuid_agent
    client.agent_uuid = "0192f3a4-7b1c-7d2e-8a3f-123456789abc" if uuid_agent else None
    return client


_ASSIGNED = json.dumps(
    {
        "assignments": [
            {"direction": "output", "unit": "Servo", "local_index": 0, "assigned_index": 3}
        ],
        "notices": [],
        "digest": "d",
    }
)


def test_assignments_are_applied_then_acknowledged():
    rust, connector = _FakeRustClient(_ASSIGNED), _FakeConnector()
    parsed = _client(rust).negotiate_io_assignments(connector, timeout_s=1.0)
    assert connector.applied == [_ASSIGNED]
    assert rust.acknowledged == 1
    assert parsed["assignments"][0]["assigned_index"] == 3


def test_legacy_agent_does_nothing():
    rust, connector = _FakeRustClient(_ASSIGNED), _FakeConnector()
    assert _client(rust, uuid_agent=False).negotiate_io_assignments(connector) is None
    assert connector.applied == [] and rust.acknowledged == 0


def test_refusal_raises_without_applying():
    rust = _FakeRustClient(None, refusal='{"error_code": "clash", "clashes": []}')
    connector = _FakeConnector()
    with pytest.raises(RuntimeError, match="refused"):
        _client(rust).negotiate_io_assignments(connector, timeout_s=1.0)
    assert connector.applied == [] and rust.acknowledged == 0


def test_no_assignments_in_time_raises():
    with pytest.raises(RuntimeError, match="No IO index assignments"):
        _client(_FakeRustClient(None)).negotiate_io_assignments(
            _FakeConnector(), timeout_s=0.1, poll_interval_s=0.02
        )
