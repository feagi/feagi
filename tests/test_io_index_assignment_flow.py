"""The UUID agent flow: poll assignments, apply them, acknowledge; legacy agents skip it."""

import json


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


def test_legacy_agent_does_nothing():
    rust, connector = _FakeRustClient(_ASSIGNED), _FakeConnector()
    assert _client(rust, uuid_agent=False).negotiate_io_assignments(connector) is None
    assert connector.applied == [] and rust.acknowledged == 0
