"""
Tests for the typed-BrainOutput BluetoothRobot and shared FEAGI args.

``BrainOutput`` and its ``Session`` are real; the agent is a fake, as in
``test_agent_session``.
"""

import argparse
import asyncio

import numpy as np
import pytest

from feagi.agent.args import add_feagi_connection_args
from feagi.agent.bluetooth import BluetoothRobot
from feagi.pns import session as session_module
from feagi.pns.brain_output import BrainOutput
from tests.test_agent_session import UUID, FakeAgent, _event

BLE = {
    "device_name": "dev",
    "service_uuid": "svc",
    "rx_uuid": "rx",
    "tx_uuid": "tx",
}
FULL_ARGV = [
    "--ip", "10.0.0.2",
    "--port", "8000",
    "--feagi-zmq-motor-port", "30010",
    "--feagi-zmq-registration-port", "30011",
    "--feagi-zmq-sensory-port", "30012",
    "--feagi-zmq-connection-timeout-ms", "5000",
    "--feagi-zmq-registration-retries", "3",
    "--feagi-zmq-heartbeat-interval-s", "1.5",
    "--feagi-http-timeout-s", "2.5",
    "--feagi-burst-period-s", "0.05",
    "--agent_id", "AGENT",
]


class FakeTransport:
    """Async transport double: queued inbound chunks, recorded outbound."""

    def __init__(self, inbound=()):
        self.inbound = list(inbound)
        self.sent = []

    async def send(self, data):
        self.sent.append(data)

    async def receive(self):
        return self.inbound.pop(0) if self.inbound else None


class DemoRobot(BluetoothRobot):
    BLUETOOTH_CONFIG = BLE
    Z_NEURON_RESOLUTION = 10

    def __init__(self, *a, **kw):
        super().__init__(*a, platform="desktop", **kw)
        self.format_calls = []

    def sensor_units(self):
        return {"RawIMU": 1}

    def motor_groups(self):
        return {0: {"positional_servo": ["a", "b"]}}

    def misc_motor_groups(self):
        return {1: (4, 1, 2)}

    def parse_sensors(self, raw):
        return {"gyroscope": (0.1, -0.2, 0.3)} if raw == b"G" else {}

    def format_motors(self, servo_targets, misc_values):
        self.format_calls.append((servo_targets, misc_values))
        return b"cmd"


# Servo and misc values as the agent library gives them: the bursts the program did not read
# in between become one event with the newest values (feagi 0.1.3, agent/mod.rs ``merge``).

_SERVO, _MISC = 1, 2  # Places in the order of registration; the sensor is first


class _BurstAgent(FakeAgent):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.frames = []  # Bursts not read yet: ({channel: position}, [misc voxels])

    def next_event(self, timeout_s):
        if self.events or not self.frames:
            self.changed = {}
            return super().next_event(timeout_s)
        for servos, voxels in self.frames:
            self.servo.update({(_SERVO, channel): value for channel, value in servos.items()})
        servos, voxels = self.frames[-1]
        volume = np.zeros((4, 1, 2), dtype=np.float32)
        for voxel in voxels:
            volume[voxel] = 1.0
        self.values = {_MISC: volume.ravel()}
        self.changed = {
            _SERVO: [channel in servos for channel in (0, 1)],  # Of the newest burst
            _MISC: [bool(voxels)],
        }
        self.frames.clear()
        return _event("burst")


def _burst(servos=None, voxels=()):
    return (servos or {}, list(voxels))


def _connected_robot():
    made = []

    def factory(*args, **kwargs):
        made.append(_BurstAgent(*args, **kwargs))
        return made[-1]

    out = BrainOutput(session_module.Session(factory))
    out.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    robot = DemoRobot("r", burst_period_s=0.05, brain_output=out)
    robot.transport = FakeTransport()
    robot.register_devices()
    out.connect()
    out.allow_motion()
    return robot, made[-1]


def test_read_misc_data_this_frame_zero_when_not_fired():
    out = BrainOutput(session_module.Session(FakeAgent))
    out.register_motor_misc_data(group=1, width=4, height=1, depth=2)
    volume = out.read_misc_data_this_frame(1, 0)
    assert volume.shape == (4, 1, 2)
    assert not volume.any()
    with pytest.raises(ValueError):
        out.read_misc_data_this_frame(7, 0)


def test_args_helper_parses_full_list_and_env_default(monkeypatch):
    monkeypatch.setenv("FEAGI_AUTH_TOKEN_B64", "ENVTOKEN")
    parser = argparse.ArgumentParser()
    add_feagi_connection_args(parser)
    args = parser.parse_args(FULL_ARGV)
    assert args.ip == "10.0.0.2"
    assert args.port == 8000
    assert args.feagi_zmq_motor_port == 30010
    assert args.feagi_zmq_registration_port == 30011
    assert args.feagi_zmq_sensory_port == 30012
    assert args.feagi_zmq_connection_timeout_ms == 5000
    assert args.feagi_zmq_registration_retries == 3
    assert args.feagi_zmq_heartbeat_interval_s == 1.5
    assert args.feagi_http_timeout_s == 2.5
    assert args.feagi_burst_period_s == 0.05
    assert args.agent_id == "AGENT"
    assert args.auth_token_b64 == "ENVTOKEN"
    explicit = parser.parse_args(FULL_ARGV + ["--auth-token-b64", "ARG"])
    assert explicit.auth_token_b64 == "ARG"


def test_bluetooth_args_override_class_fallback():
    parser = argparse.ArgumentParser()
    DemoRobot.add_arguments(parser)
    args = parser.parse_args(
        FULL_ARGV + ["--auth-token-b64", "T", "--bt-device-name", "other"]
    )
    robot = DemoRobot.from_args(args, brain_output=BrainOutput())
    assert robot.bluetooth_config["device_name"] == "other"
    assert robot.bluetooth_config["rx_uuid"] == "rx"
    assert robot.burst_period_s == 0.05


# Event-based servo targets (default "tick").


def test_tick_mode_is_the_default():
    assert BluetoothRobot.SERVO_TARGETS_MODE == "tick"


def test_tick_servo_targets_follow_real_frames():
    robot, agent = _connected_robot()
    for channel, value in ((1, 4 / 9), (1, 4 / 9), (0, 4 / 9)):
        agent.frames = [_burst({channel: value})]
        asyncio.run(robot.tick())
    first, second, third = (c[0][0] for c in robot.format_calls)
    assert set(first) == {1}
    assert first[1] == pytest.approx(4 / 9)
    assert set(second) == {1}
    assert set(third) == {0}  # channel 1 absent: it did not fire


def _unread():
    return [
        _burst({1: 0.0}),
        _burst({0: 0.0}, [(3, 0, 1)]),
        _burst({1: 1.0}, [(0, 0, 1)]),
    ]


def test_unread_bursts_give_the_newest_values(caplog):
    robot, agent = _connected_robot()
    agent.frames = _unread()
    with caplog.at_level("WARNING"):
        asyncio.run(robot.tick())
    assert agent.frames == []  # One tick leaves nothing unread
    assert len(robot.format_calls) == 1
    servo, misc = robot.format_calls[0]
    assert servo[0] == {0: 0.0, 1: 1.0}  # Both channels, ch1 with its newest target
    assert misc[1] == [(0, 0, 1)]  # Of the newest burst
    assert not any("backlog" in r.message for r in caplog.records)


def test_tick_misc_empty_when_frames_arrived_without_misc():
    robot, agent = _connected_robot()
    agent.frames = [_burst({1: 0.5}), _burst({0: 0.5})]
    asyncio.run(robot.tick())
    assert robot.format_calls[0][1] == {1: []}


def test_tick_servo_targets_empty_without_a_frame():
    robot, agent = _connected_robot()
    agent.frames = [_burst({1: 0.5})]
    asyncio.run(robot.tick())
    asyncio.run(robot.tick())  # no frame this tick
    assert robot.format_calls[1][0] == {0: {}}


def test_bad_servo_mode_raises():
    robot, agent = _connected_robot()
    robot.SERVO_TARGETS_MODE = "bogus"
    agent.frames = [_burst({1: 0.5})]
    with pytest.raises(ValueError):
        asyncio.run(robot.tick())
