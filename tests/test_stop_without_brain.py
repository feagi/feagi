"""
``brain_output.stop_without_brain``: the SDK hands it to the agent library and keeps it for the next agent.
The stop itself is the library's and is tested there.
"""

import pytest

pytest.importorskip("feagi_python_ffi.agent")

from feagi.pns import session as session_module  # noqa: E402
from feagi.pns.brain_output import BrainOutput  # noqa: E402
from tests.test_agent_session import UUID, FakeAgent  # noqa: E402


class _Agent(FakeAgent):
    too_slow = False
    refuse = False

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.stop_times = []

    def stop_without_brain(self, seconds):
        if self.refuse or seconds < 0.45:
            raise ValueError("refused")
        self.stop_times.append(seconds)
        self.moving = False

    def is_brain_too_slow(self):
        return self.too_slow

    def disconnect(self):
        self.closed = True


@pytest.fixture
def made():
    return []


@pytest.fixture
def out(made):
    def factory(*args, **kwargs):
        made.append(_Agent(*args, **kwargs))
        return made[-1]

    output = BrainOutput(session_module.Session(factory))
    output.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    output.register_motor_groups({0: {"positional_servo": ["a"]}}, z_neuron_resolution=10)
    return output


def test_off_until_called(out, made):
    out.connect()
    assert made[0].stop_times == [] and out.is_brain_too_slow() is False


def test_called_before_connect_it_is_given_to_the_agent(out, made):
    out.stop_without_brain(1.5)
    assert made == [] and out.is_brain_too_slow() is False
    out.connect()
    assert made[0].stop_times == [1.5]


def test_called_after_connect_it_is_given_at_once_with_half_a_second_by_default(out, made):
    out.connect()
    out.allow_motion()
    out.stop_without_brain()
    assert made[0].stop_times == [0.5] and not out.may_move()


def test_a_new_agent_gets_it_again(out, made):
    out.connect()
    out.stop_without_brain(2.0)
    out.reconnect()
    assert len(made) == 2 and made[1].stop_times == [2.0]


def test_reset_forgets_it(out, made):
    out.stop_without_brain()
    out._session.reset()
    out.configure(feagi_host="127.0.0.1", agent_uuid=UUID)
    out.register_motor_groups({0: {"positional_servo": ["a"]}}, z_neuron_resolution=10)
    out.connect()
    assert made[0].stop_times == []


def test_an_error_of_the_library_passes_through_and_a_refused_time_is_not_kept(out, made):
    out.connect()
    out.stop_without_brain(1.0)
    with pytest.raises(ValueError, match="refused"):
        out.stop_without_brain(0.1)
    out.reconnect()
    assert made[1].stop_times == [1.0]


def test_a_time_refused_at_connect_means_no_agent_without_the_stop(out, made):
    out.stop_without_brain(0.1)
    with pytest.raises(ValueError, match="refused"):
        out.connect()
    assert made[0].closed and not out.may_move()
    out.stop_without_brain(0.5)
    out.connect()
    assert made[1].stop_times == [0.5]


def test_too_slow_is_the_librarys_answer(out, made):
    out.connect()
    made[0].too_slow = True
    assert out.is_brain_too_slow() is True
