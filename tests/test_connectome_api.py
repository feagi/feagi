"""FEAGI has no connectome operations yet: ConnectomeAPI refuses them at once."""

from pathlib import Path
from unittest.mock import patch

import pytest

from feagi._messages import (
    CONNECTOME_CHECK_MESSAGE,
    CONNECTOME_LOAD_MESSAGE,
    CONNECTOME_SAVE_MESSAGE,
)
from feagi.connectome import ConnectomeAPI, ConnectomeAPIError


@pytest.mark.parametrize(
    "method, arguments, message",
    [
        ("upload", (b"artifact", "brain.connectome"), CONNECTOME_LOAD_MESSAGE),
        ("upload_file", ("missing.connectome",), CONNECTOME_LOAD_MESSAGE),
        ("download", (), CONNECTOME_SAVE_MESSAGE),
        ("download_to_file", ("out.connectome",), CONNECTOME_SAVE_MESSAGE),
        ("validate", (b"artifact", "brain.connectome"), CONNECTOME_CHECK_MESSAGE),
        ("validate_file", ("missing.connectome",), CONNECTOME_CHECK_MESSAGE),
        ("migrate", (b"artifact", "brain.connectome"), CONNECTOME_CHECK_MESSAGE),
        ("migrate_file", ("missing.connectome", "out.connectome"), CONNECTOME_CHECK_MESSAGE),
    ],
)
def test_refuses_without_contacting_feagi_or_touching_files(
    method: str,
    arguments: tuple,
    message: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Every operation raises the shared message and does nothing else."""
    monkeypatch.chdir(tmp_path)
    api = ConnectomeAPI("http://test:8000", timeout=5.0)

    with patch("requests.sessions.Session.request") as request:
        with pytest.raises(ConnectomeAPIError) as refusal:
            getattr(api, method)(*arguments)

    assert str(refusal.value) == message
    request.assert_not_called()
    assert not list(tmp_path.iterdir())
