import pytest


@pytest.fixture(autouse=True)
def _own_feagi_data_dir(tmp_path_factory, monkeypatch):
    """No test reads or writes the user's ``~/.feagi``."""
    monkeypatch.setenv("FEAGI_DATA_DIR", str(tmp_path_factory.mktemp("feagi-data")))
