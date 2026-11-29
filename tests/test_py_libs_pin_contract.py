"""Contract between this SDK and the ``feagi-rust-py-libs`` version it declares.

The SDK calls ``ConnectorAgent.sensor_<Unit>_register`` methods that only exist in
newer ``feagi-rust-py-libs`` builds. When the declared pin and the installed build
drift, a body fails at connect time with ``no attribute sensor_<Unit>_register``.
These tests fail on that drift instead of at connect time.
"""

from __future__ import annotations

import ast
import re
from importlib import metadata
from pathlib import Path

SDK_ROOT = Path(__file__).resolve().parent.parent
PNS_DIR = SDK_ROOT / "feagi" / "pns"
PIN_PATTERN = re.compile(r"""["']feagi[-_]rust[-_]py[-_]libs==([0-9][0-9A-Za-z.]*)["']""")
DIRECT_CALL_PATTERN = re.compile(r"self\._cache\.(sensor_[A-Za-z]+_register)\b")


def _declared_pin() -> str:
    """Return the exact ``feagi-rust-py-libs`` version pinned in ``pyproject.toml``."""
    match = PIN_PATTERN.search((SDK_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    assert match is not None, "pyproject.toml must pin feagi-rust-py-libs with =="
    return match.group(1)


def _direct_register_calls() -> set[str]:
    """Register methods ``brain_output`` calls unconditionally on the ConnectorAgent."""
    source = (PNS_DIR / "brain_output.py").read_text(encoding="utf-8")
    return set(DIRECT_CALL_PATTERN.findall(source))


def _candidate_register_groups() -> list[list[str]]:
    """Alternative-name groups in ``brain_input``; one name per group must exist."""
    tree = ast.parse((PNS_DIR / "brain_input.py").read_text(encoding="utf-8"))
    for node in tree.body:
        if (
            isinstance(node, ast.Assign)
            and any(
                isinstance(t, ast.Name) and t.id == "_SUBTYPE_TO_SENSOR_REGISTER_CANDIDATES"
                for t in node.targets
            )
        ):
            table = ast.literal_eval(node.value)
            return [list(names) for names in table.values()]
    raise AssertionError("_SUBTYPE_TO_SENSOR_REGISTER_CANDIDATES not found in brain_input.py")


def test_source_declares_register_names() -> None:
    """The scanners find the register names; guards against a silent empty scan."""
    assert "sensor_Force_register" in _direct_register_calls()
    assert any("sensor_Force_register" in group for group in _candidate_register_groups())


def test_installed_py_libs_matches_declared_pin() -> None:
    """The installed build is the exact version the SDK declares."""
    installed = metadata.version("feagi_rust_py_libs")
    assert installed == _declared_pin(), (
        f"feagi_rust_py_libs {installed} installed but pyproject.toml pins "
        f"{_declared_pin()}; reinstall the pack or SDK so they match"
    )


def test_installed_py_libs_has_every_register_method_the_sdk_calls() -> None:
    """Every ``sensor_*_register`` the SDK calls exists on the installed ConnectorAgent."""
    import feagi_rust_py_libs as frpl

    agent_cls = frpl.connector_core.ConnectorAgent
    missing = sorted(n for n in _direct_register_calls() if not hasattr(agent_cls, n))
    assert not missing, f"ConnectorAgent lacks {missing} in feagi_rust_py_libs {metadata.version('feagi_rust_py_libs')}"
    for group in _candidate_register_groups():
        assert any(hasattr(agent_cls, n) for n in group), f"ConnectorAgent has none of {group}"
