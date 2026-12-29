"""The motor examples around a loss: what they print, when they ask and what reaches the motors."""

import builtins
import importlib.util
import signal
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("feagi_python_ffi.agent")

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"
# (registered, may_move) in each turn of the loop
TURNS = [
    (True, False),  # asks
    (True, True),
    (False, True),  # away: told once
    (False, True),
    (True, True),  # back without a new registration: goes on
    (False, True),  # away again: told again
    (True, False),  # new registration, or a stop: asks
    (True, True),
]


class _Brain:
    """``brain_output`` as the example uses it; the loop ends after the last turn."""

    def __init__(self, log):
        self.log, self.turn, self.asked = log, -1, False

    def receive(self):
        self.turn += 1
        self.asked = False
        if self.turn == len(TURNS):
            raise KeyboardInterrupt
        self.log.append(("turn", self.turn))

    def is_registered(self):
        return TURNS[self.turn][0]

    def may_move(self):
        return TURNS[self.turn][1] or self.asked

    def allow_motion(self):
        self.asked = True
        return True

    def set_servo_start_positions(self, positions):
        self.log.append("start")

    def __getattr__(self, name):
        return lambda *args, **kwargs: None


@pytest.fixture(autouse=True)
def _sigterm():
    """The examples take SIGTERM over; here it only counts, so a test can't end the test run."""
    taken = []
    before = signal.signal(signal.SIGTERM, lambda *args: taken.append(True))
    yield taken
    signal.signal(signal.SIGTERM, before)


def _run(name, monkeypatch, capsys, brain_class=_Brain):
    path = EXAMPLES / name / f"example_{name}.py"
    spec = importlib.util.spec_from_file_location(f"example_{name}", path)
    example = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(example)
    log = []
    brain = brain_class(log)

    def servo(**kwargs):
        return SimpleNamespace(group_id=0, channel=0, get_angle=lambda: 10.0 if brain.may_move() and brain.is_registered() else None)

    def wheel(**kwargs):
        return SimpleNamespace(get_speed=lambda: 1.0 if brain.may_move() and brain.is_registered() else 0.0)

    monkeypatch.setattr(example, "brain_output", brain)
    monkeypatch.setattr(example, "ServoMotor", SimpleNamespace(register=servo))
    monkeypatch.setattr(example.time, "sleep", lambda s: None)
    if name == "simple_robot":
        quiet = SimpleNamespace(set_frame=lambda f: None, set_distance=lambda d: None)
        monkeypatch.setattr(example, "RotaryMotor", SimpleNamespace(register=wheel))
        monkeypatch.setattr(example, "Camera", SimpleNamespace(register=lambda **k: quiet))
        monkeypatch.setattr(example, "Infrared", SimpleNamespace(register=lambda **k: quiet))
        monkeypatch.setattr(example, "brain_input", _Brain([]))
        monkeypatch.setattr(example, "set_wheels", lambda left, right: log.append(("wheels", left, right)))
        monkeypatch.setattr(example, "set_head", lambda angle: log.append("servo"))
    else:
        monkeypatch.setattr(example, "set_servo", lambda n, angle: log.append("servo"))
    monkeypatch.setattr(builtins, "input", lambda text: log.append("ask"))
    example.main()
    turns = []
    for entry in log:
        if isinstance(entry, tuple) and entry[0] == "turn":
            turns.append([])
        elif turns:
            turns[-1].append(entry)
    return turns, capsys.readouterr().out


@pytest.mark.parametrize(
    "name, lost",
    [
        ("servo_motor", "Lost FEAGI. The servos get no commands until it is back."),
        ("simple_robot", "Lost FEAGI. The wheels are stopped until it is back."),
    ],
)
def test_a_loss_is_told_once_and_only_a_stopped_permission_asks(name, lost, monkeypatch, capsys):
    turns, out = _run(name, monkeypatch, capsys)
    assert out.count(lost) == 2
    assert [n for n, entries in enumerate(turns) if "ask" in entries] == [0, 6]
    for n, entries in enumerate(turns):
        if not TURNS[n][0]:  # Away
            assert "servo" not in entries
            assert all(e[1:] == (0.0, 0.0) for e in entries if isinstance(e, tuple))
    assert "servo" in turns[4]  # Goes on by itself
    assert turns[4][0] == "start"  # Where the servos are is told again first
    assert "start" not in turns[1]
    for entries in turns:
        if "ask" in entries:  # Nothing moves at the question, and the last wheel command before it is a stop
            before = entries[: entries.index("ask")]
            assert "servo" not in before
            assert all(e[1:] == (0.0, 0.0) for e in before if isinstance(e, tuple))
            if name == "simple_robot":
                assert [e for e in before if isinstance(e, tuple)][-1] == ("wheels", 0.0, 0.0)


NAMES = ["servo_motor", "simple_robot"]


def _brain_of(turns):
    class Brain(_Brain):
        def receive(self):
            self.turn += 1
            self.asked = False
            if self.turn == len(turns):
                raise KeyboardInterrupt
            self.log.append(("turn", self.turn))

        def is_registered(self):
            return turns[self.turn][0]

        def may_move(self):
            return turns[self.turn][1] or self.asked

    return Brain


@pytest.mark.parametrize("name", NAMES)
def test_a_pause_asks_nothing_and_stops_the_wheels(name, monkeypatch, capsys):
    paused = [(True, False), (True, True), (True, False), (True, False), (True, True)]
    turns, out = _run(name, monkeypatch, capsys, _brain_of(paused))
    assert [n for n, entries in enumerate(turns) if "ask" in entries] == [0]
    assert out.count("Check that") == 1
    for entries in turns[2:4]:
        assert "start" not in entries and "servo" not in entries
        assert all(e[1:] == (0.0, 0.0) for e in entries if isinstance(e, tuple))
    assert "servo" in turns[4]


@pytest.mark.parametrize("name", NAMES)
def test_sigterm_cleans_up_as_ctrl_c_does(name, monkeypatch, capsys, _sigterm):
    closed = []

    class Brain(_Brain):
        def receive(self):
            super().receive()
            if self.turn == 2:
                signal.raise_signal(signal.SIGTERM)

        def disconnect(self):
            closed.append([e for e in self.log if isinstance(e, tuple) and e[0] == "wheels"][-1:])

    with pytest.raises(SystemExit):
        _run(name, monkeypatch, capsys, Brain)
    assert not _sigterm, "the example took SIGTERM itself"
    assert closed == ([[("wheels", 0.0, 0.0)]] if name == "simple_robot" else [[]])
    assert "Stopping" not in capsys.readouterr().out
