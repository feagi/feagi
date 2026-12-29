"""
Tests for the genome loader, validator, repair helper, and API client.
"""

import importlib.util
from unittest.mock import patch

import pytest

from feagi.genome import (
    GenomeAPI,
    GenomeAPIError,
    GenomeLoader,
    auto_fix_genome,
    validate_genome,
)


# -------------------------------------------------------------------------
# GenomeLoader tests
# -------------------------------------------------------------------------


def test_genome_loader_load_from_absolute_path(tmp_path):
    """GenomeLoader loads genome from absolute path."""
    genome_file = tmp_path / "test_genome.genome"
    genome_data = {
        "version": "2.0",
        "blueprint": {},
        "neuron_morphologies": {},
        "physiology": {},
    }
    genome_file.write_text(
        '{"version": "2.0", "blueprint": {}, '
        '"neuron_morphologies": {}, "physiology": {}}'
    )

    loader = GenomeLoader()
    result = loader.load(str(genome_file))
    assert result == genome_data


def test_genome_loader_load_file_not_found():
    """GenomeLoader raises FileNotFoundError when file does not exist."""
    loader = GenomeLoader()
    with pytest.raises(FileNotFoundError, match="Genome file not found"):
        loader.load("/nonexistent/path/genome.genome")


def test_genome_loader_rejects_json_extension(tmp_path):
    """GenomeLoader rejects the retired external `.json` extension."""
    genome_file = tmp_path / "test_genome.json"
    genome_file.write_text("{}")

    with pytest.raises(ValueError, match=r"\.genome extension"):
        GenomeLoader().load(genome_file)


# -------------------------------------------------------------------------
# validate_genome and auto_fix_genome tests (require feagi_python_ffi)
# -------------------------------------------------------------------------


@pytest.mark.skipif(
    importlib.util.find_spec("feagi_python_ffi") is None
    or not hasattr(
        __import__("feagi_python_ffi", fromlist=["genome"]), "genome"
    ),
    reason="feagi_python_ffi.genome not available",
)
def test_validate_genome_valid():
    """validate_genome returns (True, []) for valid minimal genome."""
    genome = {
        "version": "2.0",
        "genome_id": "g-test",
        "blueprint": {},
        "neuron_morphologies": {},
        "physiology": {"simulation_timestep": 0.01, "max_age": 100},
        "brain_regions": {},
        "signatures": {},
        "stats": {},
    }
    valid, errors = validate_genome(genome)
    assert valid is True
    assert isinstance(errors, list)


@pytest.mark.skipif(
    importlib.util.find_spec("feagi_python_ffi") is None
    or not hasattr(
        __import__("feagi_python_ffi", fromlist=["genome"]), "genome"
    ),
    reason="feagi_python_ffi.genome not available",
)
def test_auto_fix_genome_returns_tuple():
    """auto_fix_genome returns (dict, int)."""
    genome = {
        "version": "2.0",
        "blueprint": {},
        "neuron_morphologies": {},
        "physiology": {},
    }
    fixed, num_fixes = auto_fix_genome(genome)
    assert isinstance(fixed, dict)
    assert isinstance(num_fixes, int)


@pytest.mark.skipif(
    importlib.util.find_spec("feagi_python_ffi") is None
    or not hasattr(
        __import__("feagi_python_ffi", fromlist=["genome"]), "genome"
    ),
    reason="feagi_python_ffi.genome not available",
)
def test_validate_repair_workflow_produces_valid_genome():
    """Repairing an invalid genome produces a valid genome."""
    genome = {
        "version": "2.0",
        "blueprint": {},
        "neuron_morphologies": {},
        "physiology": {},
    }
    fixed, num_fixes = auto_fix_genome(genome)
    valid, errors = validate_genome(fixed)
    assert valid is True, f"Repaired genome should be valid: {errors}"
    assert isinstance(fixed, dict)
    assert "version" in fixed
    assert "blueprint" in fixed
    assert "neuron_morphologies" in fixed
    assert "physiology" in fixed


# -------------------------------------------------------------------------
# GenomeAPI tests (mock requests - I/O layer outside domain under test)
# -------------------------------------------------------------------------


@pytest.fixture
def genome_api():
    """GenomeAPI instance for tests."""
    return GenomeAPI("http://test:8000", timeout=5.0)


def test_genome_api_upload(genome_api):
    """GenomeAPI.upload sends POST to /v1/genome/upload."""
    genome = {
        "version": "2.0",
        "blueprint": {},
        "neuron_morphologies": {},
        "physiology": {},
    }
    mock_response = {
        "success": True,
        "message": "Genome uploaded successfully",
        "cortical_area_count": 10,
        "brain_region_count": 2,
    }

    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 200
        mock_req.return_value.content = (
            b'{"success": true, "message": "Genome uploaded successfully", '
            b'"cortical_area_count": 10, "brain_region_count": 2}'
        )
        mock_req.return_value.json.return_value = mock_response
        mock_req.return_value.text = ""

        result = genome_api.upload(genome)

    assert result["success"] is True
    assert result["cortical_area_count"] == 10
    mock_req.assert_called_once()
    assert mock_req.call_args[0][0] == "POST"
    assert "/genome/upload" in mock_req.call_args[0][1]


def test_genome_api_download(genome_api):
    """GenomeAPI.download sends GET to /v1/genome/download."""
    mock_genome = {
        "version": "2.0",
        "blueprint": {},
        "neuron_morphologies": {},
        "physiology": {},
    }

    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 200
        mock_req.return_value.json.return_value = mock_genome
        mock_req.return_value.content = b"{}"

        result = genome_api.download()

    assert result == mock_genome


def test_genome_api_download_artifact_preserves_response_bytes(genome_api):
    """GenomeAPI exposes the encoded artifact response for file downloads."""
    artifact = b'{"genome_schema_version":3,"blueprint":{}}'

    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 200
        mock_req.return_value.content = artifact
        mock_req.return_value.text = ""

        result = genome_api.download_artifact()

    assert result == artifact


def test_genome_api_add_custom_cortical_area(genome_api):
    """GenomeAPI.add_custom_cortical_area sends correct payload."""
    mock_response = {
        "message": "Cortical area created",
        "cortical_id": "c_abc123",
    }

    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 200
        mock_req.return_value.json.return_value = mock_response
        mock_req.return_value.content = b"{}"

        result = genome_api.add_custom_cortical_area(
            cortical_name="my_area",
            cortical_dimensions=(10, 10, 10),
            coordinates_3d=(0, 0, 0),
            brain_region_id="circuit_1",
        )

    assert result["cortical_id"] == "c_abc123"
    call_kwargs = mock_req.call_args[1]
    payload = call_kwargs.get("json") or call_kwargs.get("json_data")
    assert payload["cortical_name"] == "my_area"
    assert payload["cortical_dimensions"] == [10, 10, 10]
    assert payload["coordinates_3d"] == [0, 0, 0]
    assert payload["brain_region_id"] == "circuit_1"


def test_genome_api_add_custom_cortical_area_requires_brain_region_id(genome_api):
    """A call without brain_region_id is refused before any request is sent."""
    with patch("feagi.genome.api.requests.request") as mock_req:
        with pytest.raises(TypeError):
            genome_api.add_custom_cortical_area(
                cortical_name="my_area",
                cortical_dimensions=(10, 10, 10),
                coordinates_3d=(0, 0, 0),
            )
    mock_req.assert_not_called()


def test_genome_api_download_refuses_binary_genome(genome_api):
    """FEAGI's own genome format gets the shared message, not a JSON error."""
    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 200
        mock_req.return_value.content = b"FEAGIGEN\x00\x01"

        with pytest.raises(GenomeAPIError, match="own format"):
            genome_api.download()


def test_genome_api_update_cortical_area(genome_api):
    """GenomeAPI.update_cortical_area sends PUT with changes."""
    mock_response = {
        "message": "Cortical area updated",
        "cortical_id": "c_xyz",
        "previous_cortical_id": "c_old",
    }

    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 200
        mock_req.return_value.json.return_value = mock_response
        mock_req.return_value.content = b"{}"

        result = genome_api.update_cortical_area("c_old", {"name": "NewName"})

    assert result["cortical_id"] == "c_xyz"
    call_kwargs = mock_req.call_args[1]
    payload = call_kwargs.get("json") or call_kwargs.get("json_data")
    assert payload["cortical_id"] == "c_old"
    assert payload["name"] == "NewName"


def test_genome_api_remove_cortical_area(genome_api):
    """GenomeAPI.remove_cortical_area sends DELETE with cortical_id."""
    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 200
        mock_req.return_value.json.return_value = {
            "message": "Cortical area deleted"
        }
        mock_req.return_value.content = b"{}"

        genome_api.remove_cortical_area("c_to_remove")

    call_kwargs = mock_req.call_args[1]
    payload = call_kwargs.get("json") or call_kwargs.get("json_data")
    assert payload["cortical_id"] == "c_to_remove"
    assert mock_req.call_args[0][0] == "DELETE"


def test_genome_api_list_cortical_area_ids(genome_api):
    """GenomeAPI.list_cortical_area_ids returns list from response."""
    mock_response = {"cortical_ids": ["c_1", "c_2", "c_3"]}

    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 200
        mock_req.return_value.json.return_value = mock_response
        mock_req.return_value.content = b"{}"

        result = genome_api.list_cortical_area_ids()

    assert result == ["c_1", "c_2", "c_3"]


def test_genome_api_error_on_http_4xx(genome_api):
    """GenomeAPI raises GenomeAPIError on HTTP 4xx/5xx."""
    with patch("feagi.genome.api.requests.request") as mock_req:
        mock_req.return_value.status_code = 404
        mock_req.return_value.text = "Not Found"
        mock_req.return_value.content = b""

        with pytest.raises(GenomeAPIError) as exc_info:
            genome_api.download()

    assert exc_info.value.status_code == 404
    assert "404" in str(exc_info.value)
