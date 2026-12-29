"""Tests for RGBD helper APIs in BrainOutput."""

from types import SimpleNamespace

import numpy as np
import pytest

from feagi.pns.brain_output import BrainOutput


class _FakeCache:
    """Minimal cache stub for RGBD registration/write tests."""

    def __init__(self) -> None:
        self.calls = []

    def sensor_Vision_register(self, group, count, frame_mode, image_props):
        self.calls.append(("Vision", group, count, frame_mode, image_props))

    def sensor_DepthMap_register(self, group, count, frame_mode, depth_dims):
        self.calls.append(("DepthMap", group, count, frame_mode, depth_dims))

    def sensor_depth_map_write(self, *, group, channel_index, data):
        self.calls.append(("write_depth", group, channel_index, data))


def _install_fake_frpl(monkeypatch):
    """Install a fake `feagi_python_ffi` module into sys.modules."""

    class _FrameChangeHandling:
        @staticmethod
        def Absolute():
            return "ABS"

        @staticmethod
        def Incremental():
            return "INC"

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

    class _Positioning:
        @staticmethod
        def Linear():
            return "LIN"

    fake = SimpleNamespace(
        data_structures=SimpleNamespace(
            genomic=SimpleNamespace(
                cortical_area=SimpleNamespace(
                    FrameChangeHandling=_FrameChangeHandling,
                    PercentageNeuronPositioning=_Positioning,
                ),
            ),
        ),
        connector_core=SimpleNamespace(
            data_types=SimpleNamespace(
                descriptors=_Descriptors,
            ),
        ),
    )
    monkeypatch.setitem(__import__("sys").modules, "feagi_python_ffi", fake)


def test_rgb_frame_to_depth_map_levels_returns_one_layer_potentials():
    """RGB luminance conversion produces a quantized one-layer depth plane."""
    frame = np.array(
        [[[0, 0, 0], [255, 255, 255]]],
        dtype=np.uint8,
    )
    depth = BrainOutput.rgb_frame_to_depth_map_levels(frame, 8)
    assert depth.shape == (1, 2, 1)
    assert depth[0, 0, 0] == 1.0 / 8.0
    assert depth[0, 1, 0] == 1.0


def test_depth_plane_accepts_2d_and_rejects_binned_volumes():
    """Depth writes are one layer; a binned (H, W, Z) volume is rejected."""
    plane = BrainOutput._depth_plane(np.full((2, 3), 0.5))
    assert plane.shape == (2, 3, 1)
    with pytest.raises(ValueError, match="rides on potential"):
        BrainOutput._depth_plane(np.zeros((2, 3, 8)))
    with pytest.raises(ValueError, match=r"\[0, 1\]"):
        BrainOutput._depth_plane(np.full((2, 3), 1.5))


def test_write_rgbd_tick_writes_both_streams(monkeypatch):
    """One RGBD tick writes paired Vision + DepthMap channels."""
    bo = BrainOutput()
    calls = []

    def fake_write_vision_frame(*, group, channel_index, frame_rgb):
        calls.append(("vision", group, channel_index, frame_rgb.shape))

    def fake_write_depth_map(*, group, channel_index, depth_map_xy):
        calls.append(("depth", group, channel_index, depth_map_xy.shape))

    monkeypatch.setattr(
        bo,
        "write_sensor_vision_frame",
        fake_write_vision_frame,
    )
    monkeypatch.setattr(bo, "write_sensor_depth_map", fake_write_depth_map)

    frame = np.zeros((2, 2, 3), dtype=np.uint8)
    bo.write_rgbd_tick(
        rgb_group=1,
        depth_group=5,
        channel_index=0,
        frame_rgb=frame,
        depth_levels=4,
    )

    assert calls[0] == ("vision", 1, 0, (2, 2, 3))
    assert calls[1] == ("depth", 5, 0, (2, 2, 1))
