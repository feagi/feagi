"""TEMPORARY, with ``feagi/pns/_agent_id.py``: the agent ID of a program that passes none."""

from __future__ import annotations

import base64
import errno
import os
import subprocess
import sys
import time
import uuid
from pathlib import Path

import pytest

from feagi.agent import video
from feagi.pns import _agent_id
from feagi.pns import session as session_module
from feagi.pns.brain_input import BrainInput
from feagi.pns.brain_output import BrainOutput
from feagi.pns.client import AgentType, FeagiAgentClient

NO_NAME = (
    'This program has no name. Add agent_name, for example agent_name="my_arm". '
    "Use a different name for each program on this computer"
)
CANNOT_SAVE = (
    "FEAGI can't save this program's ID in {}. Allow writing there, or set the environment "
    "variable FEAGI_DATA_DIR to another folder for this program only"
)
CANNOT_READ = (
    "This program's saved ID can't be read: {}. Allow reading it, or restore it from a backup. "
    "If you delete it, the program starts with new, empty cortical areas and no wiring, and "
    "the old ones stay until you forget that agent"
)
TOO_LONG = "Agent identifier must be at most 32 characters"
BAD_CHARACTER = "Agent identifier must not contain '/', '*', '$', '?', or '#'"
GIVEN = "0b8f4c1e-6a2d-4f3b-9c57-2d1e8a7b4c90"


class _Agent:
    is_connected = False

    def __init__(self, name, host, port, units, agent_uuid):
        self.agent_uuid = agent_uuid

    def disconnect(self):
        pass


@pytest.fixture
def data(tmp_path, monkeypatch):
    monkeypatch.setenv("FEAGI_DATA_DIR", str(tmp_path))
    return tmp_path


def _session(name, **options):
    session = session_module.Session(_Agent)
    session.add_unit(session_module.UnitSpec(session_module.MOTOR, "PositionalServo", 0))
    session.configure(host="127.0.0.1", name=name, **options)
    return session


def _files(data):
    return sorted((data / "agents").glob("*")) if (data / "agents").exists() else []


def test_made_once_kept_across_reconnects_and_reused(data):
    session = _session("arm")
    first = session.agent().agent_uuid
    made = uuid.UUID(first)
    assert made.version == 7 and made.variant == uuid.RFC_4122 and first == str(made)
    # "arm" in base32
    assert _files(data) == [data / "agents" / "mfzg2.uuid"]
    assert _files(data)[0].read_bytes() == f"{first}\n".encode()
    session.disconnect()
    assert session.agent().agent_uuid == first
    assert _session("arm").agent().agent_uuid == first


def test_a_new_name_gets_its_own_id(data):
    session = _session("arm")
    first = session.agent().agent_uuid
    session.configure(host="127.0.0.1", name="leg")
    assert session.agent().agent_uuid != first


@pytest.mark.parametrize("folder", [None, ""])
def test_the_home_folder_when_no_data_folder_is_set(tmp_path, monkeypatch, folder):
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: tmp_path))
    if folder is None:
        monkeypatch.delenv("FEAGI_DATA_DIR")
    else:
        monkeypatch.setenv("FEAGI_DATA_DIR", folder)
    _session("arm").agent()
    assert (tmp_path / ".feagi" / "agents" / "mfzg2.uuid").is_file()


_PROCESS = """
import sys
sys.path.insert(0, sys.argv[1])
from test_agent_id import _session
print("ready", flush=True)
sys.stdin.readline()
print(" ".join(_session("race%d" % n).agent().agent_uuid for n in range(30)))
"""


def test_two_processes_at_once_end_with_one_id(data):
    root = Path(__file__).resolve().parents[1]
    environment = dict(os.environ, PYTHONPATH=str(root))
    command = [sys.executable, "-c", _PROCESS, str(root / "tests")]
    pipes = dict(stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=environment)
    processes = [subprocess.Popen(command, **pipes) for _ in range(2)]
    try:
        assert [p.stdout.readline() for p in processes] == ["ready\n", "ready\n"]
        for process in processes:
            process.stdin.write("go\n")
            process.stdin.flush()
        first, second = [p.communicate(timeout=20)[0].split() for p in processes]
    finally:
        for process in processes:
            process.kill()
    assert first == second and len(set(first)) == 30
    assert [f.suffix for f in _files(data)] == [".uuid"] * 30


@pytest.mark.parametrize("hard_links", [True, False])
def test_the_loser_of_a_race_reads_the_winners(data, monkeypatch, hard_links):
    link = os.link

    def winner_first(source, target):
        Path(target).write_bytes(f"{GIVEN}\n".encode())
        if not hard_links:
            raise OSError(errno.ENOTSUP, "no hard links")
        link(source, target)

    monkeypatch.setattr(os, "link", winner_first)
    assert _session("arm").agent().agent_uuid == GIVEN
    assert [f.name for f in _files(data)] == ["mfzg2.uuid"]


def test_saved_without_hard_links(data, monkeypatch):
    def refuse(source, target):
        raise OSError(errno.EPERM, "no hard links")

    monkeypatch.setattr(os, "link", refuse)
    first = _session("arm").agent().agent_uuid
    assert [f.read_bytes() for f in _files(data)] == [f"{first}\n".encode()]


@pytest.mark.parametrize(
    "content",
    [b"", b"not an id\n", GIVEN.encode(), f"{GIVEN.upper()}\n".encode(), f"{GIVEN}\nx".encode(),
     b"00000000-0000-0000-0000-000000000000\n"],
)
def test_a_damaged_or_empty_file_is_refused_and_left(data, content):
    (data / "agents").mkdir()
    saved = data / "agents" / "mfzg2.uuid"
    saved.write_bytes(content)
    session = _session("arm")
    with pytest.raises(RuntimeError) as refused:
        session.agent()
    assert str(refused.value) == CANNOT_READ.format(saved)
    assert saved.read_bytes() == content and _files(data) == [saved]


def test_a_file_that_cannot_be_opened_is_refused(data):
    (data / "agents" / "mfzg2.uuid").mkdir(parents=True)
    with pytest.raises(RuntimeError) as refused:
        _session("arm").agent()
    assert str(refused.value) == CANNOT_READ.format(data / "agents" / "mfzg2.uuid")


@pytest.mark.skipif(os.name == "nt" or os.geteuid() == 0, reason="needs file permissions")
def test_a_folder_that_cannot_be_written_is_refused(data):
    (data / "agents").mkdir()
    (data / "agents").chmod(0o500)
    try:
        session = _session("arm")
        with pytest.raises(RuntimeError) as refused:
            session.agent()
        assert str(refused.value) == CANNOT_SAVE.format(data / "agents")
        assert session._agent is None and _files(data) == []
    finally:
        (data / "agents").chmod(0o700)


def test_an_empty_name_is_refused(data):
    with pytest.raises(RuntimeError) as refused:
        _session("").agent()
    assert str(refused.value) == NO_NAME
    assert _files(data) == []


def test_names_that_are_hard_on_file_systems_get_their_own_files(data):
    names = ["Arm", "arm", "a\\b", "..", "con", "\U0001F916" * 32]
    ids = [_session(name).agent().agent_uuid for name in names]
    assert len(set(ids)) == len(names)
    files = _files(data)
    assert len({f.name.lower() for f in files}) == len(names)
    assert all(f.is_file() and f.suffix == ".uuid" for f in files)
    assert [_session(name).agent().agent_uuid for name in names] == ids


def test_a_uuid_that_was_given_makes_no_file(data):
    assert _session("arm", agent_uuid=GIVEN).agent().agent_uuid == GIVEN
    assert list(data.iterdir()) == []
    # Only a program that gives none has one saved
    assert _session("arm").agent().agent_uuid != GIVEN
    assert len(_files(data)) == 1


@pytest.mark.parametrize(
    "name, text", [("a" * 33, TOO_LONG)] + [(f"a{c}b", BAD_CHARACTER) for c in "/*$?#"]
)
def test_a_name_the_core_refuses_makes_no_file(data, name, text):
    with pytest.raises(RuntimeError) as refused:
        _session(name).agent()
    assert str(refused.value) == text
    assert list(data.iterdir()) == []


def test_an_empty_home_is_refused(monkeypatch):
    monkeypatch.delenv("FEAGI_DATA_DIR")
    monkeypatch.setenv("HOME", "")
    monkeypatch.setattr(os, "link", lambda *_: pytest.fail("saved under an empty HOME"))
    with pytest.raises(RuntimeError) as refused:
        _session("arm").agent()
    assert str(refused.value) == CANNOT_SAVE.format("your home folder")


def test_a_half_written_file_is_waited_for(data, monkeypatch):
    (data / "agents").mkdir()
    saved = data / "agents" / "mfzg2.uuid"
    saved.write_bytes(GIVEN[:10].encode())
    waits = []

    def finish(seconds):
        waits.append(seconds)
        saved.write_bytes(f"{GIVEN}\n".encode())

    monkeypatch.setattr(time, "sleep", finish)
    assert _session("arm").agent().agent_uuid == GIVEN
    assert len(waits) == 1


def test_a_whole_file_is_kept_when_it_cannot_be_synced(data, monkeypatch):
    def refuse(source, target):
        raise OSError(errno.EPERM, "no hard links")

    real, calls = _agent_id._sync, []

    def fail_on_the_saved_file(handle):
        calls.append(handle)
        if len(calls) == 2:  # The first is the temporary file
            raise OSError(errno.EIO, "disk")
        real(handle)

    monkeypatch.setattr(os, "link", refuse)
    monkeypatch.setattr(_agent_id, "_sync", fail_on_the_saved_file)
    with pytest.raises(RuntimeError):
        _session("arm").agent()
    assert [f.name for f in _files(data)] == ["mfzg2.uuid"]
    assert _files(data)[0].stat().st_size == 37


def _descriptor(name):
    raw = bytes(4) + b"feagi".ljust(20, b"\0") + name.ljust(20, b"\0") + bytes(4)
    return base64.b64encode(raw).decode()


def _named(session):
    session.add_unit(session_module.UnitSpec(session_module.MOTOR, "PositionalServo", 0))
    session.agent()
    return session.name


@pytest.mark.parametrize("side", [BrainInput, BrainOutput])
def test_agent_name_wins_over_the_descriptor(data, monkeypatch, side):
    monkeypatch.setenv("FEAGI_AGENT_DESCRIPTOR_B64", _descriptor(b"leg"))
    session = session_module.Session(_Agent)
    side(session).configure(feagi_host="127.0.0.1", agent_name="my_arm")
    assert _named(session) == "my_arm"


@pytest.mark.parametrize("side", [BrainInput, BrainOutput])
def test_the_descriptor_names_where_no_agent_name_is_given(data, monkeypatch, side):
    monkeypatch.setenv("FEAGI_AGENT_DESCRIPTOR_B64", _descriptor(b"leg"))
    session = session_module.Session(_Agent)
    side(session).configure(feagi_host="127.0.0.1")
    assert _named(session) == "leg"


@pytest.mark.parametrize("first, second", [(BrainInput, BrainOutput), (BrainOutput, BrainInput)])
@pytest.mark.parametrize("env", [False, True])
def test_a_configure_without_a_name_erases_none(data, monkeypatch, first, second, env):
    monkeypatch.delenv("FEAGI_AGENT_DESCRIPTOR_B64", raising=False)
    session = session_module.Session(_Agent)
    named = first(session)
    named.configure(feagi_host="127.0.0.1", agent_name="my_arm")
    if env:
        monkeypatch.setenv("FEAGI_AGENT_DESCRIPTOR_B64", _descriptor(b"leg"))
    second(session).configure(feagi_host="127.0.0.1")
    assert _named(session) == "my_arm"


def test_the_client_takes_the_name_in_its_descriptor(data, monkeypatch):
    monkeypatch.delenv("FEAGI_AGENT_DESCRIPTOR_B64", raising=False)
    ids = []
    for name in (b"arm", b"leg"):
        session = session_module.Session(_Agent)
        client = FeagiAgentClient(_descriptor(name), AgentType.MOTOR, session)
        client.configure(feagi_host="127.0.0.1")
        assert _named(session) == name.decode()
        ids.append(session.agent().agent_uuid)
    assert ids[0] != ids[1]
    session = session_module.Session(_Agent)
    FeagiAgentClient("plain_name", AgentType.MOTOR, session).configure(feagi_host="127.0.0.1")
    assert _named(session) == "plain_name"


@pytest.mark.parametrize(
    "descriptor, agent_id, expected",
    [(b"leg", "video_stream_agent", "leg"), (None, "my_video", "my_video"), (None, b"arm", "arm")],
)
def test_the_video_agent_takes_its_name_in_the_clients_order(
    data, monkeypatch, descriptor, agent_id, expected
):
    monkeypatch.delenv("FEAGI_AGENT_DESCRIPTOR_B64", raising=False)
    if descriptor:
        monkeypatch.setenv("FEAGI_AGENT_DESCRIPTOR_B64", _descriptor(descriptor))
    session = session_module.Session(_Agent)
    brain_input = BrainInput(session)
    monkeypatch.setattr(brain_input, "connect", lambda: None)
    monkeypatch.setattr(video, "brain_input", brain_input)
    monkeypatch.setattr(video.Camera, "register", lambda **_: None)
    agent = video.VideoStreamAgent.__new__(video.VideoStreamAgent)
    agent.agent_id = _descriptor(agent_id) if isinstance(agent_id, bytes) else agent_id
    agent._started, agent.width, agent.height = False, 4, 4
    agent.camera_encoding, agent.camera_position = "absolute", "center"
    agent.start(
        feagi_host="127.0.0.1", feagi_port=7446, motor_port=1, api_port=2, transport="zmq",
        feagi_http_timeout_s=1.0, heartbeat_interval_s=1.0, heartbeat_join_timeout_s=1.0,
    )
    assert _named(session) == expected
