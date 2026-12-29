"""
Connectome operations on a running FEAGI instance.

FEAGI has none of these yet, so every method raises ``ConnectomeAPIError`` at
once, without contacting FEAGI or touching any file.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Literal

from feagi._messages import (
    CONNECTOME_CHECK_MESSAGE,
    CONNECTOME_LOAD_MESSAGE,
    CONNECTOME_SAVE_MESSAGE,
)
from feagi.connectome.model import ConnectomeMigrationReport

ConnectomeMode = Literal["full", "lite"]


class ConnectomeAPIError(Exception):
    """Raised when a connectome REST operation fails."""

    def __init__(
        self,
        message: str,
        status_code: int | None = None,
        response_text: str = "",
    ) -> None:
        """Initialize an error with optional HTTP response details."""
        super().__init__(message)
        self.status_code = status_code
        self.response_text = response_text


class ConnectomeAPI:
    """Not available yet: FEAGI can't load, save, check or update a connectome."""

    def __init__(self, base_url: str, timeout: float) -> None:
        """Keep the arguments of the earlier client, which have no effect yet."""
        self._base_url = base_url.rstrip("/")
        self._timeout = timeout

    def upload(self, artifact: bytes, file_name: str) -> dict[str, Any]:
        """Not available yet. Raises ``ConnectomeAPIError``."""
        raise ConnectomeAPIError(CONNECTOME_LOAD_MESSAGE)

    def upload_file(self, path: str | Path) -> dict[str, Any]:
        """Not available yet. Raises ``ConnectomeAPIError``."""
        raise ConnectomeAPIError(CONNECTOME_LOAD_MESSAGE)

    def download(self, mode: ConnectomeMode = "full") -> bytes:
        """Not available yet. Raises ``ConnectomeAPIError``."""
        raise ConnectomeAPIError(CONNECTOME_SAVE_MESSAGE)

    def download_to_file(
        self,
        path: str | Path,
        mode: ConnectomeMode = "full",
    ) -> None:
        """Not available yet. Raises ``ConnectomeAPIError``."""
        raise ConnectomeAPIError(CONNECTOME_SAVE_MESSAGE)

    def validate(
        self,
        artifact: bytes,
        file_name: str,
    ) -> ConnectomeMigrationReport:
        """Not available yet. Raises ``ConnectomeAPIError``."""
        raise ConnectomeAPIError(CONNECTOME_CHECK_MESSAGE)

    def validate_file(self, path: str | Path) -> ConnectomeMigrationReport:
        """Not available yet. Raises ``ConnectomeAPIError``."""
        raise ConnectomeAPIError(CONNECTOME_CHECK_MESSAGE)

    def migrate(self, artifact: bytes, file_name: str) -> bytes:
        """Not available yet. Raises ``ConnectomeAPIError``."""
        raise ConnectomeAPIError(CONNECTOME_CHECK_MESSAGE)

    def migrate_file(
        self,
        source: str | Path,
        destination: str | Path,
    ) -> None:
        """Not available yet. Raises ``ConnectomeAPIError``."""
        raise ConnectomeAPIError(CONNECTOME_CHECK_MESSAGE)


__all__ = [
    "ConnectomeAPI",
    "ConnectomeAPIError",
    "ConnectomeMode",
]
