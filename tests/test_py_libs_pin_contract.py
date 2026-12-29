"""Contract between this SDK and the ``feagi-python-ffi`` version it declares."""

from __future__ import annotations

import re
from importlib import metadata
from pathlib import Path

SDK_ROOT = Path(__file__).resolve().parent.parent
PIN_PATTERN = re.compile(r"""["']feagi[-_]python[-_]ffi==([0-9][0-9A-Za-z.]*)["']""")


def _declared_pin() -> str:
    """Return the exact ``feagi-python-ffi`` version pinned in ``pyproject.toml``."""
    match = PIN_PATTERN.search((SDK_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    assert match is not None, "pyproject.toml must pin feagi-python-ffi with =="
    return match.group(1)


def test_installed_python_ffi_matches_declared_pin() -> None:
    """The installed build is the exact version the SDK declares."""
    installed = metadata.version("feagi_python_ffi")
    assert installed == _declared_pin(), (
        f"feagi_python_ffi {installed} installed but pyproject.toml pins "
        f"{_declared_pin()}; reinstall the pack or SDK so they match"
    )
