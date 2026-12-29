"""FEAGI can't load or save a connectome yet: every way in says so and touches nothing."""

from unittest.mock import patch

import pytest

from feagi.cli.main import main
from feagi.engine import FeagiEngine


@pytest.mark.parametrize(
    "argv",
    [
        ["start", "--connectome", "a.connectome"],
        ["restart", "--connectome", "a.connectome"],
        ["download", "connectome", "--output", "a.connectome", "--timeout", "5", "--mode", "full"],
    ],
)
def test_a_connectome_command_fails_and_touches_nothing(argv, capsys):
    with patch("feagi.cli.feagi_process.FeagiProcessManager") as processes, patch(
        "feagi.cli.main.FeagiEngine"
    ) as engine, patch("feagi.config.ensure_default_config") as config:
        assert main(argv) == 1

    assert not processes.mock_calls  # Also: restart stops no running FEAGI
    assert not engine.mock_calls
    assert not config.mock_calls
    assert "yet" in capsys.readouterr().err


def test_the_engine_refuses_a_connectome():
    with pytest.raises(NotImplementedError, match="can't load a connectome yet"):
        FeagiEngine(feagi_path="feagi").load_connectome("a.connectome")
