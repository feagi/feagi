"""Tests for controller-facing BrainOutput helper APIs."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from feagi.pns.brain_output import BrainOutput


class _FakeCache:
    """Minimal cache stub for controller API tests."""

    def __init__(self) -> None:
        self.calls = []
        self._encoded = b"encoded"
        self.input_units: dict = {}

    def sensor_Vision_register(self, group, count, frame_mode, image_props):
        self.calls.append(("Vision", group, count, frame_mode, image_props))

    def sensor_vision_register(self, *, group, number_channels, frame_change_handling, image_properties):
        self.calls.append(
            ("simple_vision", group, number_channels, frame_change_handling, image_properties)
        )

    def sensor_vision_write(self, *, group, channel_index, data):
        self.calls.append(("write_simple_vision", group, channel_index, data))

    def sensor_segmented_vision_write(self, *, group, channel_index, data):
        self.calls.append(("write_segmented_vision", group, channel_index, data))

    def export_capabilities_json(self):
        return json.dumps(
            {
                "input_units_and_encoder_properties": dict(self.input_units),
                "output_units_and_decoder_properties": {},
            }
        )

    def import_capabilities_json(self, payload: str):
        parsed = json.loads(payload)
        inputs = parsed.get("input_units_and_encoder_properties") or {}
        self.input_units = dict(inputs)
        self.calls.append(("import_capabilities", sorted(self.input_units.keys())))

    def sensor_Proximity_register(self, group, count, frame_mode, z_res, positioning):
        self.calls.append(("Proximity", group, count, frame_mode, z_res, positioning))

    def sensor_Servo_register(self, group, count, frame_mode, z_res, positioning):
        self.calls.append(("Servo", group, count, frame_mode, z_res, positioning))

    def sensor_Shock_register(self, group, count, frame_mode, z_res, positioning):
        self.calls.append(("Shock", group, count, frame_mode, z_res, positioning))

    def sensor_MiscData_register(self, group, count, frame_mode, dims):
        self.calls.append(("MiscData", group, count, frame_mode, dims))

    def sensor_proximity_write(self, *, group, channel_index, data):
        self.calls.append(("write_proximity", group, channel_index, data))

    def sensor_servo_write(self, *, group, channel_index, data):
        self.calls.append(("write_servo", group, channel_index, data))

    def sensor_misc_data_write(self, *, group, channel_index, data):
        self.calls.append(("write_misc", group, channel_index, data))

    def sensors_encode_cached_sensor_data_to_bytes(self):
        self.calls.append(("encode",))

    def sensors_read_bytes(self):
        return self._encoded


class _FakeClient:
    """Minimal client stub for sensory send tests."""

    def __init__(self) -> None:
        self.sent = []

    def send_sensory_bytes(self, payload: bytes) -> None:
        self.sent.append(payload)


def _install_fake_frpl(monkeypatch):
    """Install a fake `feagi_python_ffi` module into sys.modules."""

    class _FrameChangeHandling:
        @staticmethod
        def Absolute():
            return "ABS"

        @staticmethod
        def Incremental():
            return "INC"

    class _Positioning:
        @staticmethod
        def Linear():
            return "LIN"

    class _Descriptors:
        class ImageXYResolution:
            def __init__(self, x, y):
                self.x = x
                self.y = y

        class ColorSpace:
            Gamma = "Gamma"

        class ColorChannelLayout:
            RGB = "RGB"

        class ImageFrameProperties:
            def __init__(self, resolution, color_space, channel_layout):
                self.resolution = resolution
                self.color_space = color_space
                self.channel_layout = channel_layout

        class MiscDataDimensions:
            def __init__(self, x, y, z):
                self.x = x
                self.y = y
                self.z = z

    fake = SimpleNamespace(
        data_structures=SimpleNamespace(
            genomic=SimpleNamespace(
                cortical_area=SimpleNamespace(
                    FrameChangeHandling=_FrameChangeHandling,
                    PercentageNeuronPositioning=_Positioning,
                )
            )
        ),
        connector_core=SimpleNamespace(
            data_types=SimpleNamespace(
                descriptors=_Descriptors,
            )
        ),
    )
    monkeypatch.setitem(__import__("sys").modules, "feagi_python_ffi", fake)


def test_receive_no_ops_when_sensory_only_mode():
    """MuJoCo sensors-only path sets _sensory_only_mode; receive must not touch motor ZMQ."""
    bo = BrainOutput()
    bo._connected = True
    bo._sensory_only_mode = True
    bo.receive()


def _install_vision_write_helpers(brain_output, monkeypatch):
    class _ImageFrameFactory:
        @staticmethod
        def new_from_array(frame_array, _color_space, _memory_layout):
            return ("frame", frame_array.shape)

    def _fake_init_helpers():
        brain_output._vision_image_frame_factory = _ImageFrameFactory
        brain_output._vision_color_space = "Gamma"
        brain_output._vision_memory_layout = "HWC"

    monkeypatch.setattr(brain_output, "_init_vision_write_helpers", _fake_init_helpers)


def test_write_sensor_vision_frame_rejects_unregistered_group():
    """Vision writes require an explicit simple or segmented registration for the group."""
    bo = BrainOutput()
    bo._cache = _FakeCache()
    bo._cache_available = True
    frame = np.zeros((2, 2, 3), dtype=np.uint8)
    with pytest.raises(RuntimeError, match="has not been registered"):
        bo.write_sensor_vision_frame(group=7, channel_index=0, frame_rgb=frame)


def test_readvertise_device_registrations_noops_when_disconnected():
    """Capability push is only valid after connect()."""
    bo = BrainOutput()
    bo._cache = _FakeCache()
    bo._connected = False
    bo._client = None
    bo.readvertise_device_registrations()


def test_is_registered_is_false_without_an_agent_client():
    output = BrainOutput()
    assert output.is_registered() is False
