"""``FeagiEngine`` and what FEAGI prints: it must never make FEAGI wait."""

import os
import sys
import time
from types import SimpleNamespace

import pytest

import feagi.paths
from feagi.engine.manager import FeagiEngine

pytestmark = pytest.mark.skipif(os.name == "nt", reason="the stand-in for FEAGI is a script with a shebang line")

# Far more than a pipe holds, on both streams, then a marker. It stays until it is stopped
_FEAGI = """#!{python}
import pathlib, sys, time
for number in range(5000):
    print(f"out {{number}} " + "x" * 100)
    print(f"err {{number}} " + "x" * 100, file=sys.stderr)
sys.stdout.flush()
sys.stderr.flush()
pathlib.Path("written").touch()
time.sleep(60)
"""


@pytest.fixture
def engine(tmp_path, monkeypatch):
    program = tmp_path / "feagi"
    program.write_text(_FEAGI.format(python=sys.executable))
    program.chmod(0o755)
    paths = SimpleNamespace(create_log_run_dir=lambda component, retention: tmp_path)
    monkeypatch.setattr(feagi.paths, "get_feagi_paths", lambda: paths)
    monkeypatch.delenv("FEAGI_DAEMON_MODE", raising=False)
    engine = FeagiEngine(feagi_path=str(program), working_dir=str(tmp_path))
    yield engine
    if engine.process is not None:
        engine.stop(timeout=1)


def test_much_output_never_makes_feagi_wait(engine, tmp_path):
    assert engine.get_logs() == ""
    assert engine.start(wait_for_ready=False)
    deadline = time.monotonic() + 10
    while not (tmp_path / "written").exists() and time.monotonic() < deadline:
        time.sleep(0.05)
    assert (tmp_path / "written").exists()
    last = engine.get_logs(lines=2).splitlines()
    assert [line.split()[:2] for line in last] == [["out", "4998"], ["out", "4999"]]
    assert engine.get_logs(lines=0) == ""
    process = engine.process
    assert engine.stop()
    assert process.poll() is not None
    assert "out 4999" in engine.get_logs()


def test_a_feagi_that_ends_at_once_has_its_errors_shown(engine, tmp_path, caplog):
    (tmp_path / "feagi").write_text("#!/bin/sh\necho 'port already in use' >&2\nexit 1\n")
    assert engine.start(wait_for_ready=True, timeout=10) is False
    assert "port already in use" in caplog.text
