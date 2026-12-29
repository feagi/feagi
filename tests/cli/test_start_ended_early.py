"""``feagi start`` and ``restart`` notice a FEAGI that ends at once, for example because its port is taken."""

import os
import stat
import sys

import pytest

from feagi import paths
from feagi.cli.main import main

pytestmark = pytest.mark.skipif(sys.platform == "win32", reason="uses a shell script as FEAGI")


@pytest.fixture
def start(tmp_path, monkeypatch):
    # The paths are kept once they are known. With those of the real home folder, restart would stop a FEAGI in use
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(paths, "_paths_instance", None)
    monkeypatch.setenv("FEAGI_DAEMON_MODE", "1")
    config = tmp_path / "config.toml"
    config.write_text("[timeouts]\nservice_startup = 2\n")  # a new script can take a second to start

    def run(command, script):
        feagi = tmp_path / "feagi"
        feagi.write_text(f"#!/bin/sh\n{script}\n")
        feagi.chmod(feagi.stat().st_mode | stat.S_IXUSR)
        monkeypatch.setenv("FEAGI_PATH", str(feagi))
        return main([command, "--config", str(config)])

    return run


@pytest.mark.parametrize("command", ["start", "restart"])
def test_a_feagi_that_ends_at_once_is_a_failure(command, start, capsys):
    result = start(command, "echo 'Address already in use' >&2; exit 1")

    said = capsys.readouterr()
    assert result == 1
    assert "successfully" not in said.out
    assert "Address already in use" in said.err


def test_a_feagi_that_keeps_running_is_a_success(start, capsys):
    result = start("start", "exec sleep 20")

    out = capsys.readouterr().out
    os.kill(int(out.split("PID: ")[1].split(")")[0]), 9)
    assert result == 0
    assert "started successfully" in out
