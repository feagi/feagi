"""
``BluetoothRobot`` and the permission to move.

``BrainOutput`` and its ``Session`` are real; the agent and the Bluetooth
transport are fakes. What allows motion is the agent library's and is tested
there.
"""

import argparse
import asyncio
import logging

import pytest

pytest.importorskip("feagi_python_ffi.agent")

from feagi.agent.bluetooth import BluetoothRobot  # noqa: E402
from feagi.pns import session as session_module  # noqa: E402
from feagi.pns.brain_output import BrainOutput  # noqa: E402
from tests.test_agent_session import UUID, FakeAgent, _event  # noqa: E402

class _Transport:
    def __init__(self, log):
        self.log = log
        self.fail_send = False

    async def connect(self):
        self.log.append("bt_connect")

    async def send(self, data):
        if self.fail_send:
            raise ConnectionError("gone")
        self.log.append(data)

    async def receive(self):
        return None

    async def disconnect(self):
        self.log.append("bt_disconnect")


class _Agent(FakeAgent):
    """
    Keeps the permission as the library does without a stop timer: a loss by
    silence doesn't end it, only the next registration does, and a pause holds it.
    """

    log: list
    held = False

    def next_event(self, timeout_s):
        moving = self.moving
        event = super().next_event(timeout_s)
        if event.kind != "nothing":
            self.log.append(event.kind)
        if event.kind == "lost":
            self.moving = moving
        elif event.kind == "connected":
            self.moving = self.held = False
        elif event.kind == "paused":
            self.held = True
        elif event.kind == "burst":
            self.held = False
        return event

    def may_move(self):
        return self.moving and not self.held

    def disconnect(self):
        self.log.append("feagi_disconnect")
        super().disconnect()


class _Robot(BluetoothRobot):
    BLUETOOTH_CONFIG = {"device_name": "d", "service_uuid": "s", "rx_uuid": "r", "tx_uuid": "t"}
    Z_NEURON_RESOLUTION = 10
    format_calls = 0

    def motor_groups(self):
        return {0: {"positional_servo": ["a"]}}

    def parse_sensors(self, raw):
        return {}

    def format_motors(self, servo_targets, misc_values):
        self.format_calls += 1
        return b"cmd"


class _Stopping(_Robot):
    def format_stop(self):
        return b"stop"


def _robot(cls=_Stopping, agent_class=_Agent):
    log, made = [], []

    def factory(*args, **kwargs):
        made.append(agent_class(*args, **kwargs))
        made[-1].log = log
        return made[-1]

    out = BrainOutput(session_module.Session(factory))
    out.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    robot = cls("r", platform="desktop", burst_period_s=0.001, brain_output=out)
    robot.transport = _Transport(log)
    robot.register_devices()
    out.connect()
    log.clear()
    return robot, made[-1], log


def _tick(robot, agent, burst=True):
    """One tick that finds a burst in which the servo fired."""
    if burst:
        agent.events.append(_event("burst"))
        agent.changed[0] = [True]
        agent.servo[(0, 0)] = 0.5
    asyncio.run(robot.tick())


def _sent(log):
    return [entry for entry in log if isinstance(entry, bytes)]


def test_without_permission_nothing_is_sent():
    robot, agent, log = _robot()
    for _ in range(3):
        _tick(robot, agent)
    assert robot.format_calls == 0
    assert _sent(log) == []


def test_the_robot_never_allows_motion():
    robot, agent, _ = _robot()
    _tick(robot, agent)
    assert agent.moving is False


def test_allowed_commands_go_out():
    robot, agent, log = _robot()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    _tick(robot, agent)
    assert _sent(log) == [b"cmd", b"cmd"]


def test_loss_sends_stop_once_before_connecting_again_and_permission_resumes():
    robot, agent, log = _robot()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    log.clear()
    agent.events = [_event("lost", lost_reason="silence"), _event("connected")]
    _tick(robot, agent, burst=False)
    assert log[:2] == ["lost", b"stop"]
    assert robot.format_calls == 1
    _tick(robot, agent, burst=False)
    _tick(robot, agent, burst=False)
    assert _sent(log) == [b"stop"]
    assert log.index(b"stop") < log.index("connected")
    assert robot.format_calls == 1

    robot.brain_output.allow_motion()
    _tick(robot, agent)
    assert _sent(log) == [b"stop", b"cmd"]


def test_loss_taken_in_by_the_sensor_send_stops_at_the_next_tick_before_connecting():
    robot, agent, log = _robot()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    log.clear()
    agent.events = [_event("lost", lost_reason="silence"), _event("connected")]
    robot.brain_output.flush_sensory_bytes()
    _tick(robot, agent, burst=False)
    assert log.index(b"stop") < log.index("connected")
    assert _sent(log) == [b"stop"]


def test_loss_and_new_registration_both_taken_in_between_two_ticks_stop():
    robot, agent, log = _robot()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    log.clear()
    agent.events = [_event("lost", lost_reason="silence"), _event("connected")]
    robot.brain_output._session.pump()
    robot.brain_output._session.pump()
    assert robot.brain_output.is_registered()
    _tick(robot, agent)
    assert _sent(log) == [b"stop"]
    assert robot.format_calls == 1


def test_pause_sends_stop_once():
    robot, agent, log = _robot()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    log.clear()
    agent.events = [_event("paused")]
    _tick(robot, agent, burst=False)
    _tick(robot, agent, burst=False)
    assert _sent(log) == [b"stop"]
    assert robot.format_calls == 1


def test_default_hook_sends_nothing():
    robot, agent, log = _robot(_Robot)
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    log.clear()
    agent.events = [_event("lost", lost_reason="silence")]
    _tick(robot, agent, burst=False)
    asyncio.run(robot.stop())
    assert _sent(log) == []


def test_stop_while_allowed_sends_once_before_both_disconnects():
    robot, agent, log = _robot()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    log.clear()
    asyncio.run(robot.stop())
    asyncio.run(robot.stop())
    assert log[:3] == [b"stop", "bt_disconnect", "feagi_disconnect"]
    assert _sent(log) == [b"stop"]


def test_stop_without_permission_sends_nothing():
    robot, agent, log = _robot()
    _tick(robot, agent)
    asyncio.run(robot.stop())
    assert _sent(log) == []


def test_stop_after_a_loss_does_not_send_again():
    robot, agent, log = _robot()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    log.clear()
    agent.events = [_event("lost", lost_reason="silence")]
    _tick(robot, agent, burst=False)
    assert robot.brain_output.may_move()  # The library still says so
    asyncio.run(robot.stop())
    assert _sent(log) == [b"stop"]


@pytest.mark.parametrize("broken", ["send", "hook"])
def test_a_failing_stop_command_is_logged_and_both_disconnect(broken, caplog):
    robot, agent, log = _robot()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    if broken == "send":
        robot.transport.fail_send = True
    else:
        robot.format_stop = lambda: 1 / 0
    with caplog.at_level(logging.ERROR, logger="feagi.agent.bluetooth"):
        asyncio.run(robot.stop())
    assert "bt_disconnect" in log and "feagi_disconnect" in log
    assert "Couldn't send the stop command" in caplog.text


def _run(robot, agent, end):
    """``run()`` with motion allowed, ended by ``end`` once a command went out."""
    out = robot.brain_output
    out.configure_from_args = lambda args: None
    robot.args = argparse.Namespace()
    robot.register_devices = lambda: None

    async def main():
        task = asyncio.ensure_future(robot.run())
        while not robot.running:
            await asyncio.sleep(0)
        out.allow_motion()
        agent.changed[0] = [True]
        agent.servo[(0, 0)] = 0.5
        agent.events.append(_event("burst"))
        while b"cmd" not in robot.transport.log:
            await asyncio.sleep(0.001)
        end(task)
        await task

    asyncio.run(asyncio.wait_for(main(), 5))  # Never hangs


def test_cancelled_run_sends_stop_once():
    robot, agent, log = _robot()
    with pytest.raises(asyncio.CancelledError):
        _run(robot, agent, lambda task: task.cancel())
    assert log.count(b"stop") == 1
    assert log.index(b"stop") < log.index("bt_disconnect")
    assert "feagi_disconnect" in log


def test_run_ended_by_an_exception_sends_stop_once():
    robot, agent, log = _robot()

    def broken(raw):
        raise KeyError("boom")

    def end(task):
        robot.parse_sensors = broken
        robot.transport.receive = _one_chunk

    async def _one_chunk():
        return b"x"

    with pytest.raises(KeyError):
        _run(robot, agent, end)
    assert log.count(b"stop") == 1
    assert "feagi_disconnect" in log




class _Timed(_Agent):
    """With ``stop_without_brain`` a gap ends the permission, also without a new registration."""

    timer = False

    def stop_without_brain(self, seconds):
        self.timer, self.moving = True, False

    def gap(self):
        if self.timer:
            self.moving = False


@pytest.mark.parametrize("timer", [True, False])
def test_a_short_gap(timer):
    robot, agent, log = _robot(agent_class=_Timed)
    if timer:
        robot.brain_output.stop_without_brain()
    robot.brain_output.allow_motion()
    _tick(robot, agent)
    log.clear()

    agent.gap()
    _tick(robot, agent, burst=False)
    _tick(robot, agent, burst=False)
    assert _sent(log).count(b"stop") == (1 if timer else 0)
    log.clear()

    _tick(robot, agent)  # The brain is back
    assert _sent(log) == ([] if timer else [b"cmd"])
    if timer:
        robot.brain_output.allow_motion()
        _tick(robot, agent)
        assert _sent(log) == [b"cmd"]
