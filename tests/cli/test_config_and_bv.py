"""
Tests for FEAGI config generation and Brain Visualizer config reading.

Verifies that:
1. Default config uses 127.0.0.1 (not 0.0.0.0) for security
2. BV reads config correctly without hardcoded conversions
3. Config is the single source of truth
"""

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest
import toml

from feagi.cli.bv import (
    BrainVisualizerLaunchError,
    _build_bv_env,
    _extract_network_settings,
    _load_feagi_config,
    _resolve_bv_binary,
)
from feagi.config import ensure_default_config, generate_default_config, network_settings


class TestConfigGeneration:
    """Test default config generation."""

    def test_default_config_uses_localhost(self, tmp_path):
        """The default configuration stays on this computer."""
        config_path = generate_default_config(tmp_path / "test_config.toml", force=True)
        config = toml.load(config_path)

        for section in ("api", "zenoh"):
            assert config[section]["bind_host"] == "127.0.0.1"
            assert config[section]["advertised_host"] == "127.0.0.1"

    def test_default_config_has_correct_structure(self, tmp_path):
        """The default configuration has FEAGI's sections and none it ignores."""
        config_path = generate_default_config(tmp_path / "test_config.toml", force=True)
        config = toml.load(config_path)

        assert set(config) == {
            "api", "zenoh", "system", "timeouts", "recovery", "mujoco_control_server",
        }
        assert network_settings(config) == ("127.0.0.1", 8000, "127.0.0.1", 7446)

    def test_default_config_has_timeouts(self, tmp_path):
        """Verify default config includes startup timeout settings."""
        config_path = generate_default_config(tmp_path / "test_config.toml", force=True)
        config = toml.load(config_path)

        assert "timeouts" in config, "Config must have [timeouts] section"
        assert "service_startup" in config["timeouts"], (
            "Config must define timeouts.service_startup"
        )
        assert isinstance(config["timeouts"]["service_startup"], (int, float))


class TestNetworkSettings:
    """Where FEAGI is reached, from its configuration."""

    def test_new_file(self, tmp_path):
        config_path = tmp_path / "test_config.toml"
        config_path.write_text(
            '[api]\nbind_host = "0.0.0.0"\nadvertised_host = "192.168.1.20"\nport = 9000\n'
            '[zenoh]\nbind_host = "0.0.0.0"\nadvertised_host = "192.168.1.21"\nport = 9001\n'
        )

        assert _extract_network_settings(_load_feagi_config(config_path)) == (
            "192.168.1.20", 9000, "192.168.1.21", 9001,
        )

    def test_old_file(self):
        config = {
            "api": {"host": "192.168.1.100", "port": "9000"},
            "websocket": {"host": "10.0.0.1", "visualization_port": 9050},
        }

        assert _extract_network_settings(config) == ("127.0.0.1", 9000, "127.0.0.1", 7446)

    def test_empty_file(self):
        assert _extract_network_settings({}) == ("127.0.0.1", 8000, "127.0.0.1", 7446)

    def test_the_address_for_listening_is_reached_on_this_computer(self):
        config = {"api": {"advertised_host": "0.0.0.0"}, "zenoh": {"advertised_host": "0.0.0.0"}}

        assert _extract_network_settings(config) == ("127.0.0.1", 8000, "127.0.0.1", 7446)

    @pytest.mark.parametrize("section", ["api", "zenoh"])
    def test_a_port_that_is_no_number_is_refused(self, section):
        with pytest.raises(BrainVisualizerLaunchError, match="Config ports must be numeric values."):
            _extract_network_settings({section: {"port": "eight"}})

    def test_bv_gets_the_agent_address(self):
        env = _build_bv_env("http://127.0.0.1:8000", "192.168.1.21", 9001)

        assert env["FEAGI_API_URL"] == "http://127.0.0.1:8000"
        assert env["FEAGI_ZENOH_ENDPOINT"] == "192.168.1.21:9001"
        assert (env["FEAGI_WS_HOST"], env["FEAGI_WS_PORT"]) == ("192.168.1.21", "9001")


class TestConfigConsistency:
    """Test consistency between default config and example config."""

    def test_example_config_api_host(self):
        """Verify example config uses 127.0.0.1 for API."""
        example_config_path = Path(__file__).parent.parent.parent / "examples" / "feagi_configuration.toml"
        
        if not example_config_path.exists():
            pytest.skip("Example config file not found")
        
        config = toml.load(example_config_path)
        
        # API should use 127.0.0.1 (for BV compatibility)
        assert config["api"]["bind_host"] == "127.0.0.1", (
            "Example config API host should be 127.0.0.1 for security"
        )


class TestEnsureDefaultConfigMigration:
    """Test migration of existing configs missing required sections."""

    def test_migrates_existing_config_missing_timeouts_section(self, tmp_path):
        """ensure_default_config adds [timeouts] when section is missing."""
        config_path = tmp_path / "feagi_configuration.toml"
        config_path.write_text('[api]\nhost = "127.0.0.1"\nport = 8000\n')
        mock_paths = MagicMock()
        mock_paths.get_default_config.return_value = config_path
        mock_paths.ensure_config_dir.side_effect = lambda: config_path.parent.mkdir(
            parents=True, exist_ok=True
        )

        with patch("feagi.paths.get_feagi_paths", return_value=mock_paths):
            result = ensure_default_config()

        assert result == config_path
        config = toml.load(config_path)
        assert "timeouts" in config
        assert config["timeouts"]["service_startup"] == 3.0
        assert config["api"]["host"] == "127.0.0.1"
        assert config["api"]["port"] == 8000

    def test_migrates_existing_config_timeouts_section_missing_service_startup(self, tmp_path):
        """ensure_default_config adds service_startup when [timeouts] exists but key is missing."""
        config_path = tmp_path / "feagi_configuration.toml"
        config_path.write_text(
            '[api]\nhost = "127.0.0.1"\nport = 8000\n\n[timeouts]\n# empty\n'
        )
        mock_paths = MagicMock()
        mock_paths.get_default_config.return_value = config_path

        with patch("feagi.paths.get_feagi_paths", return_value=mock_paths):
            result = ensure_default_config()

        assert result == config_path
        config = toml.load(config_path)
        assert config["timeouts"]["service_startup"] == 3.0

    def test_does_not_overwrite_existing_timeouts_values(self, tmp_path):
        """ensure_default_config does not overwrite existing timeouts.service_startup."""
        config_path = tmp_path / "feagi_configuration.toml"
        config_path.write_text(
            '[api]\nhost = "127.0.0.1"\nport = 8000\n\n[timeouts]\nservice_startup = 10.0\n'
        )
        mock_paths = MagicMock()
        mock_paths.get_default_config.return_value = config_path

        with patch("feagi.paths.get_feagi_paths", return_value=mock_paths):
            result = ensure_default_config()

        assert result == config_path
        config = toml.load(config_path)
        assert config["timeouts"]["service_startup"] == 10.0


class TestWindowsBVBinaryResolution:
    """Test Windows Brain Visualizer binary/PCK resolution."""

    def test_resolves_remote_windows_binary_with_remote_pck(self, tmp_path):
        """Resolve BrainVisualizer-Remote executable and matching PCK."""
        package_dir = tmp_path / "feagi_bv_windows"
        windows_bin = package_dir / "bin" / "windows"
        windows_bin.mkdir(parents=True, exist_ok=True)
        remote_exe = windows_bin / "BrainVisualizer-Remote.exe"
        remote_pck = windows_bin / "BrainVisualizer-Remote.pck"
        remote_exe.write_text("")
        remote_pck.write_text("")

        spec = SimpleNamespace(submodule_search_locations=[str(package_dir)])
        with patch("feagi.cli.bv.platform.system", return_value="Windows"), patch(
            "feagi.cli.bv.importlib.util.find_spec", return_value=spec
        ):
            binary, working_dir = _resolve_bv_binary()

        assert binary == remote_exe
        assert working_dir == windows_bin

    def test_prefers_valid_binary_pck_pair_when_one_pair_incomplete(self, tmp_path):
        """Select complete pair when another executable lacks its PCK."""
        package_dir = tmp_path / "feagi_bv_windows"
        windows_bin = package_dir / "bin" / "windows"
        windows_bin.mkdir(parents=True, exist_ok=True)

        (windows_bin / "BrainVisualizer.exe").write_text("")
        # Intentionally omit BrainVisualizer.pck
        remote_exe = windows_bin / "BrainVisualizer-Remote.exe"
        remote_pck = windows_bin / "BrainVisualizer-Remote.pck"
        remote_exe.write_text("")
        remote_pck.write_text("")

        spec = SimpleNamespace(submodule_search_locations=[str(package_dir)])
        with patch("feagi.cli.bv.platform.system", return_value="Windows"), patch(
            "feagi.cli.bv.importlib.util.find_spec", return_value=spec
        ):
            binary, working_dir = _resolve_bv_binary()

        assert binary == remote_exe
        assert working_dir == windows_bin

    def test_raises_error_when_no_valid_windows_binary_pck_pair_exists(self, tmp_path):
        """Raise launch error when no complete Windows runtime pair exists."""
        package_dir = tmp_path / "feagi_bv_windows"
        windows_bin = package_dir / "bin" / "windows"
        windows_bin.mkdir(parents=True, exist_ok=True)
        (windows_bin / "BrainVisualizer-Remote.exe").write_text("")
        # PCK intentionally missing

        spec = SimpleNamespace(submodule_search_locations=[str(package_dir)])
        with patch("feagi.cli.bv.platform.system", return_value="Windows"), patch(
            "feagi.cli.bv.importlib.util.find_spec", return_value=spec
        ), pytest.raises(BrainVisualizerLaunchError, match="BV Windows runtime not found"):
            _resolve_bv_binary()


class TestLinuxBVBinaryResolution:
    """Test Linux Brain Visualizer package and binary selection."""

    def test_resolves_x86_64_remote_binary(self, tmp_path):
        """x86_64 Linux loads feagi_bv_linux and the x86_64 export."""
        package_dir = tmp_path / "feagi_bv_linux"
        bin_dir = package_dir / "bin"
        bin_dir.mkdir(parents=True)
        binary_path = bin_dir / "BrainVisualizer-Remote.x86_64"
        binary_path.write_text("")

        spec = SimpleNamespace(submodule_search_locations=[str(package_dir)])
        with patch("feagi.cli.bv.platform.system", return_value="Linux"), patch(
            "feagi.cli.bv.platform.machine", return_value="x86_64"
        ), patch("feagi.cli.bv.importlib.util.find_spec", return_value=spec):
            binary, working_dir = _resolve_bv_binary()

        assert binary == binary_path
        assert working_dir == bin_dir

    def test_resolves_aarch64_remote_binary(self, tmp_path):
        """aarch64 Linux loads feagi_bv_linux_arm64 and the arm64 export."""
        package_dir = tmp_path / "feagi_bv_linux_arm64"
        bin_dir = package_dir / "bin"
        bin_dir.mkdir(parents=True)
        binary_path = bin_dir / "BrainVisualizer-Remote.arm64"
        binary_path.write_text("")

        spec = SimpleNamespace(submodule_search_locations=[str(package_dir)])
        with patch("feagi.cli.bv.platform.system", return_value="Linux"), patch(
            "feagi.cli.bv.platform.machine", return_value="aarch64"
        ), patch("feagi.cli.bv.importlib.util.find_spec", return_value=spec):
            binary, working_dir = _resolve_bv_binary()

        assert binary == binary_path
        assert working_dir == bin_dir

    def test_arm64_machine_name_uses_arm64_package(self, tmp_path):
        """arm64 is the same CPU as aarch64 and selects the ARM64 package."""
        package_dir = tmp_path / "feagi_bv_linux_arm64"
        bin_dir = package_dir / "bin"
        bin_dir.mkdir(parents=True)
        binary_path = bin_dir / "BrainVisualizer-Remote.arm64"
        binary_path.write_text("")

        spec = SimpleNamespace(submodule_search_locations=[str(package_dir)])
        with patch("feagi.cli.bv.platform.system", return_value="Linux"), patch(
            "feagi.cli.bv.platform.machine", return_value="arm64"
        ), patch("feagi.cli.bv.importlib.util.find_spec", return_value=spec):
            binary, _working_dir = _resolve_bv_binary()

        assert binary == binary_path

    def test_rejects_unknown_linux_architecture(self):
        """An unrecognized Linux CPU does not select a package."""
        with patch("feagi.cli.bv.platform.system", return_value="Linux"), patch(
            "feagi.cli.bv.platform.machine", return_value="riscv64"
        ), pytest.raises(
            BrainVisualizerLaunchError, match="Unsupported Linux architecture"
        ):
            _resolve_bv_binary()
