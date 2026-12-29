"""Every example compiles, imports only what exists, and names no earlier connection setting."""

import ast
import importlib
import re
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"
PROGRAMS = sorted(EXAMPLES.rglob("*.py"))
TEXTS = sorted(p for p in EXAMPLES.rglob("*") if p.suffix in (".py", ".md", ".toml", ".txt"))
#: Packages an example asks the user to install for one device
OPTIONAL = {"pyrealsense2"}


def test_there_are_examples():
    assert PROGRAMS and TEXTS


@pytest.mark.parametrize("path", PROGRAMS, ids=lambda p: p.name)
def test_the_example_compiles_and_its_imports_exist(path):
    source = path.read_text(encoding="utf-8")
    compile(source, str(path), "exec")
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name.split(".")[0] not in OPTIONAL:
                    importlib.import_module(alias.name)
        elif isinstance(node, ast.ImportFrom):
            module = importlib.import_module(node.module)
            for alias in node.names:
                if not hasattr(module, alias.name):
                    importlib.import_module(f"{node.module}.{alias.name}")


@pytest.mark.parametrize("path", TEXTS, ids=lambda p: str(p.relative_to(EXAMPLES)))
def test_no_earlier_connection_setting(path):
    found = re.findall(r"5555|5558|5564|30001|zmq|auth_token|AUTH_TOKEN", path.read_text(encoding="utf-8"), re.I)
    assert not found
