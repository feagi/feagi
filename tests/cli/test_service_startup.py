"""``feagi start`` and ``restart`` need no [timeouts] section."""

from unittest.mock import patch

import pytest

from feagi.cli.main import main


def _run(command, config_text, tmp_path):
    config_path = tmp_path / "config.toml"
    config_path.write_text(config_text)
    with patch("feagi.cli.feagi_process.FeagiProcessManager") as processes, patch(
        "feagi.cli.main.FeagiEngine"
    ) as engine, patch("time.sleep") as sleep:
        manager = processes.return_value
        # start looks first whether FEAGI runs already, restart whether it has to stop one
        manager.is_running.side_effect = [False, True]
        engine.return_value.config = __import__("toml").loads(config_text)
        engine.return_value.process.pid = 123
        return main([command, "--config", str(config_path)]), sleep, engine.return_value


@pytest.mark.parametrize("command", ["start", "restart"])
@pytest.mark.parametrize("config_text", ["", "[timeouts]\n"])
def test_the_default_wait_is_used(command, config_text, tmp_path):
    result, sleep, _ = _run(command, config_text, tmp_path)

    assert result == 0
    sleep.assert_called_once_with(3.0)


@pytest.mark.parametrize("command", ["start", "restart"])
def test_a_wait_that_is_no_number_is_refused(command, tmp_path, capsys):
    result, _, engine = _run(command, '[timeouts]\nservice_startup = "soon"\n', tmp_path)

    assert result == 1
    assert not engine.start.mock_calls
    assert "Config timeouts.service_startup must be a numeric value." in capsys.readouterr().err
