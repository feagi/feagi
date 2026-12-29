"""
``brain_input`` and ``brain_output`` on the shared agent connection.

The agent is a fake: what a motor gives and when a body may move are the agent
library's rules and are tested there. Here: what the SDK asks of it and what it
does with the answers.
"""

from types import SimpleNamespace

import signal

import numpy as np
import pytest

pytest.importorskip("feagi_python_ffi.agent")

import importlib  # noqa: E402

from feagi.pns import session as session_module  # noqa: E402
from feagi.pns.brain_input import BrainInput  # noqa: E402
from feagi.pns.brain_output import BrainOutput  # noqa: E402
from feagi.pns.outputs.motor import SPEED_BY_CONTROLLER, RotaryMotor, ServoMotor  # noqa: E402


brain_output_module = importlib.import_module("feagi.pns.brain_output")

UUID = "0b8f4c1e-6a2d-4f3b-9c57-2d1e8a7b4c90"


def _event(kind, **extra):
    fields = dict(refused=0, too_old=None, is_dead=False, error=None, lost_reason=None)
    fields.update(extra)
    return SimpleNamespace(kind=kind, **fields)


class FakeAgent:
    def __init__(self, name, host, port, units, agent_uuid):
        self.args = (name, host, port, len(units))
        self.events = [_event("connected")]
        self.is_connected = False
        self.moving = False
        self.values = {}
        self.servo = {}
        self.speed = {}
        self.changed = {}
        self.written = []
        self.positions = []
        self.sent = 0
        self.servos, self.pointers = self.servo, {}
        self.steps, self.reported_pointers = [], []
        self.top_speeds = []

    def set_top_speed(self, unit, channel, per_second):
        self.top_speeds.append((unit, channel, per_second))

    def set_speed_by_controller(self, unit, channel):
        self.top_speeds.append((unit, channel, "controller"))

    def set_pointer_top_speed(self, unit, channel, axis, per_second):
        self.top_speeds.append((unit, channel, axis, per_second))

    def set_pointer_speed_by_controller(self, unit, channel, axis):
        self.top_speeds.append((unit, channel, axis, "controller"))

    def describe_steps(self, steps):
        self.steps = list(steps)

    def read_pointer(self, unit, channel, axis):
        return self.pointers.get((unit, channel, axis))

    def set_pointer_start_position(self, unit, channel, axis, position):
        self.positions.append((unit, channel, axis, position))

    def report_pointer_position(self, unit, channel, axis, position):
        self.reported_pointers.append((unit, channel, axis, position))

    def next_event(self, timeout_s):
        if not self.events:
            return _event("nothing")
        event = self.events.pop(0)
        if event.kind == "connected":
            self.is_connected = True
        if event.kind == "lost":
            self.is_connected, self.moving = False, False
        return event

    def allow_motion(self):
        self.moving = True
        return True

    def may_move(self):
        return self.moving

    def set_sensor(self, unit, area, channel, values):
        self.written.append((unit, area, channel, list(values)))

    def set_sensor_spectrum(self, unit, area, channel, spectrum):
        self.written.append((unit, area, channel, list(spectrum)))

    def set_sensor_token(self, unit, area, channel, token):
        self.written.append((unit, area, channel, token))

    def motor_spectrum(self, unit, area):
        return self.values.get(unit)

    def motor_picture(self, unit, area):
        return self.values.get(unit)

    def read_pose(self, unit, channel):
        return self.values.get(unit)

    def send(self):
        self.sent += 1
        return self.sent

    def motor_values(self, unit, area):
        return self.values.get(unit)

    def changed_channels(self, unit):
        return self.changed.get(unit)

    def read_servo(self, unit, channel):
        return self.servo.get((unit, channel)) if self.moving else None

    def read_servo_speed(self, unit, channel):
        return self.speed.get((unit, channel))

    def report_position(self, unit, channel, position):
        self.positions.append((unit, channel, position))

    def set_start_position(self, unit, channel, position):
        self.positions.append((unit, channel, position))

    def disconnect(self):
        self.is_connected = False


@pytest.fixture
def made():
    return []


@pytest.fixture
def session(made):
    def factory(*args, **kwargs):
        made.append(FakeAgent(*args, **kwargs))
        return made[-1]

    return session_module.Session(factory)


def _output(session):
    output = BrainOutput(session)
    output.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    return output


def test_old_arguments_are_taken_and_named(session, monkeypatch):
    said = []
    monkeypatch.setattr(
        brain_output_module.logger, "warning", lambda text, *args: said.append(text % args)
    )
    output = BrainOutput(session)
    output.configure(feagi_host="127.0.0.1", agent_uuid=UUID, transport="zmq")
    assert "`transport` no longer does anything. You can remove it." in said


def test_nothing_moves_until_motion_is_allowed(session, made):
    output = _output(session)
    servo = ServoMotor(range=(0.0, 180.0))
    output.register_output(servo)
    output.connect()
    agent = made[-1]
    agent.servo[(0, 0)] = 1.0
    start = servo.get_angle()
    output.receive()
    assert servo.get_angle() == start
    assert output.read_positional_servo_targets(0) == {}
    assert output.allow_motion() is True
    output.receive()
    assert servo.get_angle() == pytest.approx(180.0)
    assert output.read_positional_servo_targets(0) == {0: 1.0}


def test_rotary_reads_zero_when_the_library_gives_nothing(session, made):
    output = _output(session)
    motor = RotaryMotor()
    output.register_output(motor)
    output.connect()
    agent = made[-1]
    agent.events = [_event("burst")]
    agent.values[0] = np.array([0.5], dtype=np.float32)
    agent.changed[0] = [True]
    output.receive()
    assert motor.get_speed() == pytest.approx(0.5)
    assert output.read_rotary_motor_targets(0) == {0: 0.5}
    agent.events = [_event("lost", lost_reason="silent")]
    agent.values.clear()
    output.receive()
    assert motor.get_speed() == 0.0
    assert output.read_rotary_motor_targets(0) == {0: 0.0}


def _rotary(session, made, **options):
    output = _output(session)
    motor = RotaryMotor(**options)
    output.register_output(motor)
    output.connect()
    agent = made[-1]
    agent.events = [_event("burst")]
    agent.values[0] = np.array([0.5], dtype=np.float32)
    agent.changed[0] = [True]
    output.receive()
    return output, motor, agent


def test_no_speed_stays_over_a_reconnect(session, made):
    output, motor, _ = _rotary(session, made)
    output.reconnect()
    assert motor.get_speed() == 0.0


def test_a_one_way_motor_stops_at_zero_on_loss(session, made):
    output, motor, agent = _rotary(session, made, bidirectional=False)
    agent.events = [_event("lost", lost_reason="silent")]
    agent.values.clear()
    output.receive()
    assert motor.get_speed() == 0.0


@pytest.mark.parametrize(
    "command, speed", [(0.0, 0.0), (0.5, 0.5), (1.0, 1.0), (-0.5, 0.0), (-1.0, 0.0)]
)
def test_a_one_way_motor_runs_forward_only(command, speed):
    motor = RotaryMotor(bidirectional=False)
    motor._on_motor_command(command)
    assert motor.get_speed() == speed


@pytest.mark.parametrize("bidirectional", [True, False])
@pytest.mark.parametrize("command, scale", [(float("nan"), 1.0), (float("inf"), 0.0), (float("-inf"), 0.0)])
def test_a_command_that_is_not_a_number_stands_still(bidirectional, command, scale):
    motor = RotaryMotor(bidirectional=bidirectional)
    motor._on_motor_command(1.0)
    motor.absolute_command_scale = scale
    motor._on_motor_command(command)
    assert motor.get_speed() == 0.0


@pytest.mark.parametrize(
    "bidirectional, command, speed",
    [(True, float("inf"), 1.0), (True, float("-inf"), -1.0), (False, float("inf"), 1.0), (False, float("-inf"), 0.0)],
)
def test_an_infinite_command_is_clamped(bidirectional, command, speed):
    motor = RotaryMotor(bidirectional=bidirectional)
    motor._on_motor_command(command)
    assert motor.get_speed() == speed


def test_a_stop_the_brain_fires_stops_a_one_way_motor(session, made):
    output, motor, agent = _rotary(session, made, bidirectional=False)
    assert motor.get_speed() == 0.5
    agent.values[0] = np.array([0.0], dtype=np.float32)
    agent.changed[0] = [True]
    session.pump()
    output.receive()
    assert motor.get_speed() == 0.0


def test_a_stop_taken_in_by_send_reaches_the_motor(session, made):
    output, motor, agent = _rotary(session, made)
    agent.values[0] = np.array([0.0], dtype=np.float32)
    agent.changed[0] = [False]
    output.receive()
    assert motor.get_speed() == 0.0


def test_a_loss_is_acted_on_before_connecting_again(session, made):
    output, motor, agent = _rotary(session, made)
    agent.events = [_event("lost", lost_reason="silent"), _event("connected")]
    agent.values.clear()
    output.receive()
    assert motor.get_speed() == 0.0
    assert len(agent.events) == 1


def test_a_servo_gain_is_refused(session):
    output = _output(session)
    with pytest.raises(NotImplementedError, match=r"^FEAGI doesn't support a servo gain yet\. Set gain to 1\.0\.$"):
        output.register_output(ServoMotor(range=(0.0, 100.0), gain=2.0))


def test_a_loss_taken_in_by_send_stops_the_motors_before_connecting(session, made):
    output, motor, agent = _rotary(session, made)
    agent.events = [_event("lost", lost_reason="silent"), _event("connected")]
    agent.values.clear()
    session.pump()
    session.send()
    assert len(agent.events) == 1
    output.receive()
    assert motor.get_speed() == 0.0
    assert len(agent.events) == 1


def test_signed_sensor_keeps_its_sign_and_range(session, made):
    output = _output(session)
    output.register_sensor_units({"Force": 1}, z_neuron_resolution=10)
    output.connect()
    output.write_sensor_signed_scalar(unit_key="Force", group=0, channel_index=0, scalar_neg1_1=-0.5)
    assert made[-1].written == [(0, 0, 0, [-0.5])]
    with pytest.raises(ValueError):
        output.write_sensor_signed_scalar(unit_key="Force", group=0, channel_index=0, scalar_neg1_1=2.0)


def test_raw_imu_writes_three_areas(session, made):
    output = _output(session)
    output.register_sensor_units({"RawIMU": 1}, z_neuron_resolution=10)
    output.connect()
    output.write_sensor_raw_imu(
        group=0, channel_index=0, accelerometer_xyz=(0.1, 0.2, 0.3),
        gyroscope_xyz=(0.0, 0.0, 0.0),
        magnetometer_xyz=(0.0, 0.0, 1.0),
    )
    assert [area for _, area, _, _ in made[-1].written] == [0, 1, 2]


def test_one_connection_for_both_sides(session, made):
    output = _output(session)
    output.register_sensor_units({"Proximity": 1}, z_neuron_resolution=10)
    inputs = BrainInput(session)
    inputs.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    output.connect()
    inputs.connect()
    assert len(made) == 1
    output.disconnect()
    assert made[-1].is_connected, "brain_input still uses the connection"
    inputs.disconnect()
    assert not made[-1].is_connected


def test_motor_frame_received_is_a_property(session, made):
    output = _output(session)
    output.register_output(RotaryMotor())
    output.connect()
    output.receive()
    assert output.motor_frame_received is False


def test_stimulating_by_id_is_refused(session):
    inputs = BrainInput(session)
    with pytest.raises(NotImplementedError, match="stimulating areas by ID"):
        inputs.send_raw_bytes(b"")


def test_a_camera_picture_reaches_the_agent_with_rows_from_the_top(made):
    class PictureAgent(FakeAgent):
        def shape(self, unit, area):
            return {"kind": "picture", "width": 4, "height": 2, "colours": 3, "channels": 1}

        def set_sensor_picture(self, unit, area, channel, picture):
            self.written.append((unit, area, channel, picture))

    def factory(*args, **kwargs):
        made.append(PictureAgent(*args, **kwargs))
        return made[-1]

    shared = session_module.Session(factory)
    output = _output(shared)
    output.register_simple_vision_groups([("camera", 4, 2, 3, "vision", 0)])
    output.connect()
    frame = np.zeros((2, 4, 3), dtype=np.uint8)
    frame[0, 3] = (200, 0, 0)
    output.write_sensor_vision_frame(group=0, channel_index=0, frame_rgb=frame)
    output.flush_sensory_bytes()
    assert made[-1].written == [(0, 0, 0, frame.tobytes())]

    # While FEAGI is being connected the library knows no shape
    made[-1].shape = lambda unit, area: None
    output.write_sensor_vision_frame(group=0, channel_index=0, frame_rgb=frame)
    output.flush_sensory_bytes()
    assert len(made[-1].written) == 1


def test_a_servo_gives_no_angle_without_a_command_and_none_again_when_it_ends(session, made):
    output = _output(session)
    servo = ServoMotor(range=(0.0, 100.0))
    output.register_output(servo)
    output.connect()
    agent = made[-1]
    output.receive()
    assert servo.get_angle() is None
    assert output.read_positional_servo_targets(0) == {}
    agent.moving = True
    agent.servos[(0, 0)] = 0.25
    session.pump()
    output.receive()
    assert servo.get_angle() == pytest.approx(25.0)
    # A pause: the library gives nothing
    del agent.servos[(0, 0)]
    output.receive()
    assert servo.get_angle() is None
    assert output.read_positional_servo_targets(0) == {}


def test_a_servo_step_is_described_before_connecting(session, made):
    output = _output(session)
    output.register_motor_groups(
        {0: {"positional_servo": ["joint"]}}, z_neuron_resolution=10,
        positional_servo_incremental_step_0_1={0: 0.02},
    )
    output.connect()
    assert made[-1].steps == [(0, 0.02)]


def test_a_pointer_gives_only_what_the_library_gives(session, made):
    output = _output(session)
    output.register_motor_angular_pointer(group=0, width=3, height=1, depth=10)
    output.connect()
    agent = made[-1]
    output.report_pointer_positions("angular_pointer", {(0, 1): -0.5})
    assert agent.reported_pointers == [(0, 0, 1, -0.5)]
    output.receive()
    assert output.read_decoded_motor_values("angular_pointer") == {}
    agent.pointers[(0, 0, 1)] = -0.4
    session.pump()
    output.receive()
    assert output.read_decoded_motor_values("angular_pointer", 0) == {(0, 1, "absolute"): -0.4}


def test_a_reset_value_is_no_command_for_a_one_way_motor(session, made):
    output = _output(session)
    motor = RotaryMotor(bidirectional=False)
    output.register_output(motor)
    output.connect()
    agent = made[-1]
    agent.values[0] = np.array([0.6], dtype=np.float32)
    agent.changed[0] = [True]
    session.pump()
    output.receive()
    # Lost and allowed again between two calls: the library's 0, nothing fired
    agent.values[0] = np.array([0.0], dtype=np.float32)
    agent.changed[0] = [False]
    output.receive()
    assert motor.get_speed() == 0.0
    # A program that keeps the last value has to see the 0
    assert output.read_decoded_motor_values("rotary_motor") == {(0, 0, "absolute"): 0.0}


def test_a_step_and_a_top_speed_stay_over_a_new_agent(session, made):
    output = _output(session)
    output.register_motor_groups(
        {0: {"positional_servo": ["joint"]}}, z_neuron_resolution=20,
        positional_servo_incremental_step_0_1={0: 0.02},
    )
    output.register_output(ServoMotor(range=(0.0, 100.0)))
    output.connect()
    output.set_top_speeds("positional_servo", {(0, 0): 0.5})
    output.disconnect()
    output.register_motor_muscle_group(group=1, channel_count=1, z_neuron_resolution=10)
    output.connect()
    assert len(made) == 2
    assert made[-1].steps == [(0, 0.02)]
    assert made[-1].top_speeds == [(0, 0, 0.5)]


def test_all_three_speed_limits_reach_the_agent_and_stay(session, made):
    output = _output(session)
    for top_speed in (None, 0.5, SPEED_BY_CONTROLLER):
        output.register_output(ServoMotor(top_speed=top_speed))
    output.connect()
    given = [(0, 1, 0.5), (0, 2, "controller")]
    assert made[-1].top_speeds == given
    output.disconnect()
    output.register_motor_muscle_group(group=1, channel_count=1, z_neuron_resolution=10)
    output.connect()
    assert len(made) == 2 and made[-1].top_speeds == given
    output.set_top_speeds("positional_servo", {(0, 0): SPEED_BY_CONTROLLER, (0, 1): None, (0, 2): 2.0})
    assert made[-1].top_speeds[2:] == [(0, 0, "controller"), (0, 1, None), (0, 2, 2.0)]


def test_a_pointer_speed_by_controller_reaches_the_agent(session, made):
    output = _output(session)
    output.register_motor_angular_pointer(group=0, width=3, height=1, depth=10)
    output.connect()
    output.set_top_speeds("angular_pointer", {(0, 4): SPEED_BY_CONTROLLER})
    assert made[-1].top_speeds == [(0, 1, 1, "controller")]


def _servo_with_a_start_position(session, made):
    output = _output(session)
    output.register_output(ServoMotor(range=(0.0, 100.0)))
    output.connect()
    output.set_servo_start_positions({(0, 0): 25.0})
    return output, made[-1]


def test_a_start_position_is_given_again_after_a_new_limit(session, made):
    output, agent = _servo_with_a_start_position(session, made)
    output.set_top_speeds("positional_servo", {(0, 0): 0.5})
    assert agent.positions == [(0, 0, 0.25), (0, 0, 0.25)]


def test_no_start_position_is_given_again_after_a_burst(session, made):
    output, agent = _servo_with_a_start_position(session, made)
    agent.events.append(_event("burst"))  # It may have carried a command
    session.pump()
    output.set_top_speeds("positional_servo", {(0, 0): 0.5})
    assert agent.positions == [(0, 0, 0.25)]


def test_no_start_position_is_given_again_after_a_report(session, made):
    output, agent = _servo_with_a_start_position(session, made)
    session.report_position(("motor", "PositionalServo", 0), 0, 0.4)
    output.set_top_speeds("positional_servo", {(0, 0): 0.5})
    assert agent.positions == [(0, 0, 0.25), (0, 0, 0.4)]


def test_no_start_position_is_given_again_after_a_reconnect(session, made):
    output, agent = _servo_with_a_start_position(session, made)
    agent.events += [_event("lost", lost_reason="silence"), _event("connected")]
    session.pump()
    session.pump()
    output.set_top_speeds("positional_servo", {(0, 0): 0.5})
    assert agent.positions == [(0, 0, 0.25)]


@pytest.mark.parametrize("connected", [False, True])
def test_registering_a_servo_again_without_a_top_speed_is_cautious(session, made, connected):
    output = _output(session)
    output.register_output(ServoMotor(channel_index=0, top_speed=0.5))
    if connected:
        output.connect()
    output.register_output(ServoMotor(channel_index=0))
    session.agent()
    # A new agent is cautious by itself, a connected one has to be told
    assert made[-1].top_speeds == ([(0, 0, 0.5), (0, 0, None)] if connected else [])


def test_the_brains_speed_is_read_when_the_controller_limits_it(session, made):
    output = _output(session)
    servo = ServoMotor(range=(0.0, 100.0), top_speed=SPEED_BY_CONTROLLER)
    output.register_output(servo)
    output.connect()
    agent = made[-1]
    agent.moving = True
    agent.servos[(0, 0)] = 0.25
    output.receive()
    assert servo.get_speed_0_1() == 1.0
    agent.speed[(0, 0)] = 0.0
    output.receive()
    assert servo.get_speed_0_1() == 0.0


def test_a_wrong_top_speed_is_refused_by_the_library(session):
    agent_module = pytest.importorskip("feagi_python_ffi.agent")
    session = session_module.Session(agent_module.Agent)
    output = BrainOutput(session)
    output.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    output.register_output(ServoMotor(top_speed=0.0))
    with pytest.raises(agent_module.ValueRefused, match="top speed"):
        session.agent()


def test_the_library_takes_all_three_speed_limits(session):
    agent_module = pytest.importorskip("feagi_python_ffi.agent")
    session = session_module.Session(agent_module.Agent)
    output = BrainOutput(session)
    output.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    for top_speed in (None, 0.5, SPEED_BY_CONTROLLER):
        output.register_output(ServoMotor(top_speed=top_speed))
    try:
        session.agent()
    finally:
        session.disconnect()


def test_the_first_ctrl_c_stops_a_client_and_disconnect_still_leaves(monkeypatch):
    from feagi.pns.client import FeagiAgentClient

    handlers, left = {}, []
    monkeypatch.setattr(signal, "signal", lambda number, handler: handlers.update({number: handler}))
    client = FeagiAgentClient.__new__(FeagiAgentClient)
    client.agent_id = "stopping"
    client._connected = True
    client._session = SimpleNamespace(is_connected=True, leave=left.append)
    client.setup_graceful_shutdown()
    handlers[signal.SIGINT](signal.SIGINT, None)
    assert not client.is_connected()
    client.disconnect()
    assert left == ["client"]


def test_refused_arguments_say_what_to_use(session, monkeypatch):
    said = []
    monkeypatch.setattr(
        brain_output_module.logger, "warning", lambda text, *args: said.append(text % args)
    )
    output = _output(session)

    with pytest.raises(ValueError) as step:
        output.register_motor_groups(
            {0: {"positional_servo": ["joint"]}}, z_neuron_resolution=10,
            positional_servo_incremental_step_0_1={0: 2.0},
        )
    assert str(step.value) == (
        "positional_servo_incremental_step_0_1[0] is 2.0. Use a value above 0, at most 1."
    )
    with pytest.raises(ValueError) as unit:
        output.report_pointer_positions("pointer", {(0, 0): 0.5})
    assert str(unit.value) == (
        "unit is 'pointer', which isn't allowed. Use 'spatial_pointer' or 'angular_pointer'."
    )
    with pytest.raises(ValueError) as size:
        output.register_motor_spatial_pointer(group=0, width=0, height=1, depth=1)
    assert str(size.value) == (
        "width, height, depth or number_channels is 0 or less. Set all four above 0."
    )
    with pytest.raises(NotImplementedError) as kind:
        output.send_raw_bytes = BrainInput(session).send_raw_bytes
        output.send_raw_bytes(b"")
    assert str(kind.value) == (
        "FEAGI doesn't support stimulating areas by ID yet. Remove it from your program."
    )
    output.register_motor_spatial_pointer(
        group=0, width=4, height=4, depth=4, encoding="incremental"
    )
    assert said[-1] == (
        "An incremental pointer now gives a target position, not a step. Update how your program uses it."
    )



def _connected(session, output):
    output.connect()
    return output


def test_sound_goes_in_and_comes_out(session, made):
    frpl = pytest.importorskip("feagi_python_ffi")
    output = _output(session)
    output.register_sensor_units({"AudioInput": 1}, z_neuron_resolution=10, audio_window_size=8, audio_hop_size=4, audio_phase_steps=4)
    output.register_motor_audio_output(group=0, window_size=8, hop_size=4, phase_steps=4, number_channels=2)
    _connected(session, output)
    data_types = frpl.connector_core.data_types
    frame = data_types.AudioSpectrumFrame(data_types.AudioSpectrumProperties.new_linear(16000, 8, 4, 4, -80, 0))
    frame.set_column(1, 0.5, 3)
    output.write_sensor_audio_spectrum(group=0, channel_index=0, frame=frame)
    agent = made[-1]
    assert agent.written[-1][3] == [(0.0, 0), (0.5, 3), (0.0, 0), (0.0, 0), (0.0, 0)]
    heard = output.read_motor_audio_spectrum(group=0, channel_index=1)
    assert list(heard.get_magnitudes()) == [0.0] * 5  # nothing from the brain: silence
    unit = next(i for i, s in enumerate(session.units()) if s.unit == "AudioOutput")
    agent.values[unit] = [(0.0, 0)] * 5 + [(0.0, 0), (0.0, 0), (1.0, 2), (0.0, 0), (0.0, 0)]
    heard = output.read_motor_audio_spectrum(group=0, channel_index=1)
    assert list(heard.get_magnitudes()) == [0.0, 0.0, 1.0, 0.0, 0.0]
    assert list(heard.get_phase_steps())[2] == 2


def test_no_picture_and_no_joint_until_the_brain_gives_one(session, made):
    output = _output(session)
    output.register_motor_simple_vision_output(group=0, width=2, height=1)
    output.register_motor_pose_estimation(group=0, width=4, height=4, depth=3)
    _connected(session, output)
    agent = made[-1]
    places = {s.unit: i for i, s in enumerate(session.units())}
    assert output.read_motor_simple_vision_output(group=0, channel_index=0) is None
    assert output.read_motor_pose_estimation(group=0, channel_index=0).get_joints() == [None] * 3
    agent.values[places["SimpleVisionOutput"]] = bytes(6)
    assert output.read_motor_simple_vision_output(group=0, channel_index=0) is None
    agent.values[places["SimpleVisionOutput"]] = bytes([1, 2, 3, 4, 5, 6])
    assert output.read_motor_simple_vision_output(group=0, channel_index=0) is not None
    agent.values[places["PoseEstimation"]] = [None, (0.25, 0.5, 1.0), None]
    joints = output.read_motor_pose_estimation(group=0, channel_index=0).get_joints()
    assert joints == [None, (0.25, 0.5, 1.0), None]
    output.receive()  # reads none of these as numbers


def test_each_text_token_goes_once(session, made):
    from feagi.pns.inputs.text import TextStream

    text = TextStream(tokenizer_json_path="unused")
    text._tokenizer = SimpleNamespace(encode=lambda _: [7, 9])
    sensors = BrainInput(session)
    sensors.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    sensors.register_input(text)
    sensors.connect()
    text.set_text("two words")
    for _ in range(3):
        sensors.send()
    assert [w[3] for w in made[-1].written] == [7, 9]


def test_a_pointer_moved_by_hand_is_said_per_channel_and_axis(session, made):
    output = _output(session)
    output.register_motor_spatial_pointer(group=0, width=4, height=4, depth=4, number_channels=2)
    output.connect()
    output.set_pointer_start_positions("spatial_pointer", {(0, 1): 0.25, (0, 5): 0.75})
    assert made[-1].positions == [(0, 0, 1, 0.25), (0, 1, 2, 0.75)]


def test_no_black_picture_after_a_new_registration(session, made):
    output = _output(session)
    output.register_motor_simple_vision_output(group=0, width=2, height=1)
    _connected(session, output)
    agent = made[-1]
    agent.values[0] = bytes(6)
    agent.changed[0] = [True]
    agent.events = [_event("burst")]
    output.receive()
    assert output.read_motor_simple_vision_output(group=0, channel_index=0) is not None  # a black one the brain made
    agent.changed[0] = [False]
    agent.events = [_event("lost", lost_reason="silence"), _event("connected")]
    output.receive()
    output.receive()
    assert output.read_motor_simple_vision_output(group=0, channel_index=0) is None


def test_the_speed_of_a_servo_is_the_brains_and_full_until_it_says_one(session, made):
    from feagi.pns.outputs.motor import ServoMotor, read_positional_servo_target_speed_snapshot

    output = _output(session)
    servo = ServoMotor(range=(0.0, 100.0))
    servo.control_semantics = "absolute_target_incremental_speed"
    output.register_output(servo)
    _connected(session, output)
    agent = made[-1]
    agent.moving = True

    def read():
        agent.events = [_event("burst")]
        output.receive()
        values = output.read_decoded_motor_values("positional_servo")
        return read_positional_servo_target_speed_snapshot(values, group_id=0, channel_index=0)

    assert read() == (None, None)
    agent.servo[(0, 0)] = 0.5
    assert read() == (0.5, 1.0)
    agent.speed[(0, 0)] = 0.0
    agent.changed[0] = [True]  # the speed area fired
    assert read() == (0.5, 0.0) and servo.get_speed_0_1() == 0.0
    del agent.servo[(0, 0)]
    assert read() == (None, None)


def _burst(session, agent, fired=None):
    """One burst, with what fired in it, taken in as ``send`` and ``receive`` do."""
    agent.changed[0] = fired or [False]
    agent.events = [_event("burst")]
    session.pump()


def _commanded_servo(session, made, top_speed):
    output = _output(session)
    servo = ServoMotor(range=(0.0, 100.0), top_speed=top_speed)
    output.register_output(servo)
    output.connect()
    agent = made[-1]
    agent.moving = True
    agent.servos[(0, 0)] = 0.5
    _burst(session, agent, [True])
    output.receive()
    return output, servo, agent


def test_by_controller_a_value_a_report_shifted_is_no_command(session, made):
    output, servo, agent = _commanded_servo(session, made, SPEED_BY_CONTROLLER)
    sequence = servo._rx_command_seq
    agent.servos[(0, 0)] = 0.45  # the library keeps the target of steps near the joint
    _burst(session, agent)
    output.receive()
    assert output.read_decoded_motor_values("positional_servo") == {}
    assert servo._rx_command_seq == sequence
    assert output.read_positional_servo_targets(0) == {0: 0.5}


def test_by_controller_a_command_taken_in_by_send_arrives_once(session, made):
    output, servo, agent = _commanded_servo(session, made, SPEED_BY_CONTROLLER)
    sequence = servo._rx_command_seq
    agent.changed[0] = [True]  # the same target once more
    agent.events = [_event("burst")]
    session.send()
    _burst(session, agent)
    output.receive()
    assert output.read_decoded_motor_values("positional_servo") == {(0, 0, "absolute"): 0.5}
    assert servo._rx_command_seq == sequence + 1
    output.receive()
    assert output.read_decoded_motor_values("positional_servo") == {}
    assert servo._rx_command_seq == sequence + 1


def test_by_controller_no_burst_between_two_receives_loses_a_command(session, made):
    output, servo, agent = _commanded_servo(session, made, SPEED_BY_CONTROLLER)
    sequence = servo._rx_command_seq
    _burst(session, agent, [True])
    _burst(session, agent)
    output.receive()
    assert servo._rx_command_seq == sequence + 1


@pytest.mark.parametrize("end", ["loss", "start_position", "nothing_read"])
def test_by_controller_an_ended_command_is_dropped(session, made, end):
    output, servo, agent = _commanded_servo(session, made, SPEED_BY_CONTROLLER)
    sequence = servo._rx_command_seq
    _burst(session, agent, [True])
    if end == "loss":
        agent.events = [_event("lost", lost_reason="silent"), _event("connected")]
        session.pump()
        session.pump()
        agent.moving = True
    elif end == "start_position":
        output.set_servo_start_positions({(0, 0): 25.0})
    else:
        del agent.servos[(0, 0)]
        output.receive()
        agent.servos[(0, 0)] = 0.5
    _burst(session, agent)
    output.receive()
    assert output.read_decoded_motor_values("positional_servo") == {}
    assert servo._rx_command_seq == sequence


@pytest.mark.parametrize("top_speed", [None, 0.5])
def test_in_the_other_modes_every_step_of_a_glide_is_handed_on(session, made, top_speed):
    output, servo, agent = _commanded_servo(session, made, top_speed)
    sequence = servo._rx_command_seq
    for step, position in enumerate((0.55, 0.6, 0.65), start=1):
        agent.servos[(0, 0)] = position
        _burst(session, agent)
        output.receive()
        assert output.read_decoded_motor_values("positional_servo") == {(0, 0, "absolute"): position}
        assert servo._rx_command_seq == sequence + step


def test_a_pointer_by_controller_gives_only_commands(session, made):
    output = _output(session)
    output.register_motor_angular_pointer(group=0, width=3, height=1, depth=10)
    output.connect()
    output.set_top_speeds("angular_pointer", {(0, 1): SPEED_BY_CONTROLLER})
    agent = made[-1]
    agent.pointers.update({(0, 0, 0): 0.1, (0, 0, 1): 0.5})
    agent.changed[0] = [True]
    agent.events = [_event("burst")]
    session.send()
    _burst(session, agent)
    output.receive()
    assert output.read_decoded_motor_values("angular_pointer")[(0, 1, "absolute")] == 0.5
    agent.pointers.update({(0, 0, 0): 0.2, (0, 0, 1): 0.4})
    _burst(session, agent)
    output.receive()
    # Axis 0 keeps the rule of a glide, axis 1 is by controller
    assert output.read_decoded_motor_values("angular_pointer") == {(0, 0, "absolute"): 0.2}


def _dead_output(session, made):
    output = _output(session)
    output.register_output(RotaryMotor())
    output.connect()
    return output, made[-1]


def _bursts(output, agent, *dead):
    for is_dead in dead:
        agent.events = [_event("burst", is_dead=is_dead)]
        output.receive()


def test_death_is_given_once_per_start_of_firing(session, made):
    output, agent = _dead_output(session, made)
    assert output.take_death() is False
    _bursts(output, agent, True)
    assert output.take_death() is True
    assert output.take_death() is False
    _bursts(output, agent, True, True)  # held firing
    assert output.take_death() is False
    _bursts(output, agent, False, True)
    assert output.take_death() is True


def test_death_in_a_burst_taken_in_by_send(session, made):
    output, agent = _dead_output(session, made)
    agent.events = [_event("burst", is_dead=True)]
    session.send()
    _bursts(output, agent, False)
    assert output.take_death() is True


def test_death_stays_over_a_silent_burst_before_it_is_taken(session, made):
    output, agent = _dead_output(session, made)
    _bursts(output, agent, True, False)
    assert output.take_death() is True
    assert output.take_death() is False


@pytest.mark.parametrize("how", ["lost", "connected", "disconnect", "reset"])
def test_a_new_connection_or_a_loss_forgets_death_and_rearms(session, made, how):
    output, agent = _dead_output(session, made)
    _bursts(output, agent, True)
    if how == "disconnect":
        session.disconnect()
        output.connect()
        agent = made[-1]
    elif how == "reset":
        session.reset()
        output = _dead_output(session, made)[0]
        agent = made[-1]
    else:
        agent.events = [_event(how, lost_reason="silent")]
        output.receive()
    assert output.take_death() is False
    _bursts(output, agent, True)
    assert output.take_death() is True


@pytest.mark.parametrize("speed", [0.5, None])
def test_an_agent_that_refused_a_limit_is_never_used(speed):
    made = []

    class Refusing(FakeAgent):
        def set_top_speed(self, unit, channel, per_second):
            raise ValueError("refused")

        def describe_steps(self, steps):
            if speed is None:
                raise ValueError("refused")

        def disconnect(self):
            self.closed = True

    def factory(*args, **kwargs):
        made.append(Refusing(*args, **kwargs))
        return made[-1]

    session = session_module.Session(factory)
    output = _output(session)
    if speed:
        output.register_output(ServoMotor(top_speed=speed))
    else:  # The step of a servo is a limit too
        output.register_motor_groups(
            {0: {"positional_servo": ["joint"]}}, z_neuron_resolution=10,
            positional_servo_incremental_step_0_1={0: 0.02},
        )
    for attempt in (1, 2):
        with pytest.raises(ValueError, match="refused"):
            session.agent()
        assert len(made) == attempt and made[-1].closed
        assert not session.is_connected and not session.may_move()


def test_motion_can_be_allowed_right_after_connect():
    class Early(FakeAgent):
        """As the library: connected at once, motion only after the event was taken."""

        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.is_connected = True

        def allow_motion(self):
            self.moving = not self.events
            return self.moving

    session = session_module.Session(Early)
    output = _output(session)
    output.register_output(ServoMotor())
    output.connect()
    assert output.allow_motion()


@pytest.mark.parametrize("side", [BrainOutput, BrainInput])
def test_the_agent_gets_the_uuid_that_was_given(side):
    given = []

    def factory(*args, **kwargs):
        given.append(kwargs)
        return FakeAgent(*args, **kwargs)

    session = session_module.Session(factory)
    session.add_unit(session_module.UnitSpec(session_module.MOTOR, "PositionalServo", 0))
    side(session).configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    session.agent()
    assert given == [{"agent_uuid": UUID}]


def test_the_client_hands_the_uuid_to_the_agent(session, made):
    from feagi.pns.client import AgentType, FeagiAgentClient

    client = FeagiAgentClient("client", AgentType.MOTOR, session)
    client.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    session.add_unit(session_module.UnitSpec(session_module.MOTOR, "PositionalServo", 0))
    client.connect()
    assert client.is_connected() and len(made) == 1


def _text():
    from feagi.pns.inputs.text import TextStream

    text = TextStream(tokenizer_json_path="unused")
    text._tokenizer = SimpleNamespace(encode=lambda _: [7])
    return text


def _refused():
    return pytest.raises(RuntimeError, match=session_module.PARTS_FIXED_MESSAGE)


def test_a_part_added_after_connecting_is_refused_until_disconnected(session, made):
    output = _output(session)
    output.register_sensor_units({"Proximity": 1}, z_neuron_resolution=10)
    output.connect()
    with _refused():
        output.register_motor_muscle_group(group=1, channel_count=1, z_neuron_resolution=10)
    output.receive()
    assert len(made) == 1 and made[0].is_connected and len(session.units()) == 1
    output.disconnect()
    output.register_motor_muscle_group(group=1, channel_count=1, z_neuron_resolution=10)
    output.connect()
    assert len(made) == 2 and made[-1].args[3] == 2


def test_everything_added_before_connecting_registers_once(session, made):
    output = _output(session)
    output.register_sensor_units({"Proximity": 1}, z_neuron_resolution=10)
    output.register_output(ServoMotor(range=(0.0, 100.0)))
    output.register_output(ServoMotor(range=(0.0, 100.0)))
    output.connect()
    output.receive()
    assert len(made) == 1 and made[0].args[3] == 2


def test_a_later_servo_channel_is_refused_and_leaves_nothing_behind(session, made):
    output = _output(session)
    output.register_output(ServoMotor(range=(0.0, 100.0)))
    output.connect()
    with _refused():
        output.register_output(ServoMotor(range=(0.0, 100.0)))
    assert len(made) == 1 and [s.channels for s in session.units()] == [1]
    output.disconnect()
    servo = ServoMotor(range=(0.0, 100.0))
    output.register_output(servo)
    output.connect()
    assert servo.channel == 1 and [s.channels for s in session.units()] == [2]
    assert len(made) == 2


def test_removing_a_part_after_connecting_is_refused(made, session):
    output = _output(session)
    output.register_simple_vision_groups([("camera", 4, 2, 3, "vision", 0)])
    output.connect()
    with _refused():
        output.drop_cached_vision_units()
    assert len(made) == 1 and len(session.units()) == 1 and output._vision_modes
    output.disconnect()
    output.drop_cached_vision_units()
    assert not session.units()


def test_a_camera_and_a_sensor_refused_while_connected_can_be_added_after(session, made):
    output = _output(session)
    output.register_sensor_units({"Proximity": 1}, z_neuron_resolution=10)
    inputs = BrainInput(session)
    inputs.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    output.connect()
    camera = [("camera", 4, 2, 3, "vision", 0)]
    with _refused():
        output.register_simple_vision_groups(camera)
    with _refused():
        inputs.register_input(_text())
    assert inputs.get_input_count() == 0 and inputs._next_group_id == 0
    output.disconnect()
    output.register_simple_vision_groups(camera)
    inputs.register_input(_text())
    output.connect()
    assert len(made) == 2 and made[-1].args[3] == 3


def test_no_motor_value_is_given_in_the_receive_that_takes_in_a_loss():
    made = []

    class Keeping(FakeAgent):
        """As the library without a stop timer: after a loss its reads still give the last burst."""

        def next_event(self, timeout_s):
            moving = self.moving
            event = super().next_event(timeout_s)
            if event.kind == "lost":
                self.moving = moving
            return event

    def factory(*args, **kwargs):
        made.append(Keeping(*args, **kwargs))
        return made[-1]

    session = session_module.Session(factory)
    output = _output(session)
    wheel, servo = RotaryMotor(), ServoMotor()
    output.register_output(wheel)
    output.register_output(servo)
    output.register_motor_misc_data(group=0, width=1, height=1, depth=2)
    output.connect()
    agent = made[-1]
    output.allow_motion()
    places = {unit: session.place((session_module.MOTOR, unit, 0)) for unit in ("RotaryMotor", "PositionalServo", "MiscOutput")}
    agent.values = {places["RotaryMotor"]: np.array([0.5]), places["MiscOutput"]: np.array([0.0, 1.0])}
    agent.servo[(places["PositionalServo"], 0)] = 0.5
    agent.changed = {place: [True] for place in places.values()}
    agent.events.append(_event("burst"))
    output.receive()
    assert wheel.get_speed() == 0.5 and servo.get_angle() is not None and output.read_misc_data(0) is not None

    agent.events.append(_event("lost", lost_reason="silence"))
    session.send()  # Takes the loss in, as brain_input.send() does
    output.receive()
    assert not output.is_registered()
    assert wheel.get_speed() == 0.0
    assert servo.get_angle() is None
    assert not np.any(output.read_misc_data(0))
    assert not np.any(output.read_misc_data_this_frame(0))
    assert not any(output.read_rotary_motor_targets(0).values())
    assert output.read_positional_servo_targets(0) == {}


@pytest.mark.parametrize("reading", [None, float("nan"), float("inf"), -float("inf")])
def test_no_reading_from_the_position_source_is_skipped(session, made, reading):
    output = _output(session)
    output.register_output(ServoMotor(range=(0.0, 100.0), channel_index=0))
    output.register_output(ServoMotor(range=(0.0, 100.0), channel_index=1))
    output.connect()
    output.set_position_source(lambda: {(0, 0): reading, (0, 1): 50.0})
    output.receive()
    assert made[-1].positions == [(0, 1, 0.5)]


def test_a_reading_just_past_the_end_is_the_end_and_further_out_is_said_once(session, made, monkeypatch):
    output = _output(session)
    output.register_output(ServoMotor(range=(0.0, 100.0), channel_index=0))
    output.register_output(ServoMotor(range=(0.0, 100.0), channel_index=1))
    motor = RotaryMotor()
    output.register_output(motor)
    output.connect()
    agent = made[-1]

    def report(unit, channel, position):
        if not 0.0 <= position <= 1.0:
            raise ValueError("refused by the library")
        agent.positions.append((unit, channel, position))

    agent.report_position = report
    said = []
    monkeypatch.setattr(brain_output_module.logger, "warning", lambda text, *args: said.append(text % args))
    rotary = session.place((session_module.MOTOR, "RotaryMotor", 0))
    agent.events = [_event("burst")]
    agent.values[rotary] = np.array([0.5])
    agent.changed[rotary] = [True]
    output.set_position_source(lambda: {(0, 0): 105.0, (0, 1): 106.0})
    output.receive()
    output.receive()
    assert agent.positions == [(1, 0, 1.0), (1, 0, 1.0)] or agent.positions == [(0, 0, 1.0), (0, 0, 1.0)]
    assert said == ["refused by the library"]
    assert motor.get_speed() == 0.5
    agent.positions.clear()
    output.set_position_source(lambda: {(0, 0): -5.0})
    output.receive()
    assert [p[2] for p in agent.positions] == [0.0]


def test_an_error_of_the_position_source_is_not_hidden(session, made):
    output = _output(session)
    output.register_output(ServoMotor())
    output.connect()

    def broken():
        raise KeyError("sensor")

    output.set_position_source(broken)
    with pytest.raises(KeyError):
        output.receive()


@pytest.mark.parametrize("unit", ["Proximity", "Servo"])
def test_nan_is_no_reading_for_an_unsigned_sensor(session, made, unit):
    output = _output(session)
    output.register_sensor_units({unit: 1}, z_neuron_resolution=10)
    output.connect()
    output.write_sensor_scalar(unit_key=unit, group=0, channel_index=0, scalar_0_1=float("nan"))
    assert made[-1].written == []
    output.write_sensor_scalar(unit_key=unit, group=0, channel_index=0, scalar_0_1=float("inf"))
    assert made[-1].written == [(0, 0, 0, [1.0])]


@pytest.mark.parametrize("inverted", [False, True])
def test_nan_is_no_reading_for_an_infrared_sensor(session, made, inverted):
    from feagi.pns.inputs.numeric import Infrared

    inputs = BrainInput(session)
    inputs.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    sensor = Infrared(inverted=inverted)
    inputs.register_input(sensor)
    inputs.connect()
    sensor.set_distance(float("nan"))
    inputs.send()
    assert made[-1].written == []


@pytest.mark.parametrize("groups_first", [True, False])
def test_registering_a_servo_and_its_group_keeps_the_larger_count(session, groups_first):
    output = _output(session)
    by_group = lambda: output.register_motor_groups(
        {0: {"positional_servo": ["a", "b", "c"]}}, z_neuron_resolution=20
    )
    servo = ServoMotor()
    if groups_first:
        by_group()
        output.register_output(servo)
    else:
        output.register_output(servo)
        by_group()
    assert [s.channels for s in session.units()] == [3]
    another = ServoMotor()
    output.register_output(another)
    assert (servo.channel, another.channel) == (0, 1)
    assert [s.channels for s in session.units()] == [3]


@pytest.mark.parametrize("kind", ["rotary_motor", "muscle"])
def test_a_loss_gives_one_zero_to_a_program_that_reads_values(session, made, kind):
    output = _output(session)
    output.register_motor_groups({0: {kind: ["a", "b"]}}, z_neuron_resolution=10)
    output.connect()
    agent = made[-1]
    agent.events = [_event("burst")]
    agent.values[0] = np.array([0.5, 0.0])
    agent.changed[0] = [True, False]
    output.receive()
    assert output.read_decoded_motor_values(kind) == {(0, 0, "absolute"): 0.5}
    agent.events = [_event("lost", lost_reason="silence")]
    agent.values.clear()
    output.receive()
    assert output.read_decoded_motor_values(kind) == {(0, 0, "absolute"): 0.0}
    output.receive()
    assert output.read_decoded_motor_values(kind) == {}


def test_data_after_a_silence_counts_as_connected_again(session, made):
    output = _output(session)
    output.register_output(RotaryMotor())
    output.connect()
    agent = made[-1]
    agent.events = [_event("lost", lost_reason="silence")]
    output.receive()
    agent.is_connected = True  # The same registration: no new "connected"
    agent.events = [_event("burst")]
    output.receive()
    session.connect(0.2)
    output.readvertise_device_registrations()
