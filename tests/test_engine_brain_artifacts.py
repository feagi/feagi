"""Tests for selecting the genome FEAGI starts with."""

from pathlib import Path
from types import SimpleNamespace

import pytest

from feagi.engine import FeagiEngine


@pytest.mark.parametrize("content", [b'{"blueprint":{}}', b"FEAGIGEN\x0c\x00\xe1"])
def test_engine_takes_a_genome_of_either_format(tmp_path: Path, content: bytes) -> None:
    artifact_path = tmp_path / "brain.genome"
    artifact_path.write_bytes(content)
    engine = FeagiEngine(feagi_path="feagi")

    assert engine.load_genome(str(artifact_path)) is engine
    assert engine.genome_path == artifact_path


def test_engine_rejects_invalid_genome_extension(tmp_path: Path) -> None:
    artifact_path = tmp_path / "brain.json"
    artifact_path.write_text("{}")

    with pytest.raises(ValueError, match=r"\.genome extension"):
        FeagiEngine(feagi_path="feagi").load_genome(str(artifact_path))


def test_engine_reports_a_missing_genome(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError):
        FeagiEngine(feagi_path="feagi").load_genome(str(tmp_path / "brain.genome"))


def test_engine_passes_the_genome_to_feagi(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    artifact_path = tmp_path / "brain.genome"
    artifact_path.write_text("{}")
    captured_command: list[str] = []

    class DummyProcess:
        pid = 123

        @staticmethod
        def poll() -> None:
            return None

    def capture_popen(command: list[str], **_kwargs: object) -> DummyProcess:
        captured_command.extend(command)
        return DummyProcess()

    monkeypatch.delenv("FEAGI_DAEMON_MODE", raising=False)
    paths = SimpleNamespace(create_log_run_dir=lambda component, retention: tmp_path)
    monkeypatch.setattr("feagi.paths.get_feagi_paths", lambda: paths)
    monkeypatch.setattr("feagi.engine.manager.subprocess.Popen", capture_popen)
    engine = FeagiEngine(feagi_path="feagi", working_dir=str(tmp_path))
    engine.load_genome(str(artifact_path))

    assert engine.start(wait_for_ready=False)
    assert captured_command == ["feagi", "--genome", str(artifact_path)]
    engine.process = None
