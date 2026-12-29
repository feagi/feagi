"""The depth of a pixel reaches the brain at the same place as its colour."""

import numpy as np
import pytest

from feagi.pns.brain_output import BrainOutput
from feagi.pns.session import Session


class _FakeAgent:
    """Keeps what is written. Nothing connects."""

    def __init__(self, *args, **kwargs):
        self.written = []

    def set_sensor(self, unit, area, channel, values):
        self.written.append((channel, list(values)))

    def disconnect(self):
        pass


def _by_pair(output, width, height):
    output.register_rgbd_sensor_pair(
        rgb_group=0,
        depth_group=0,
        rgb_resolution_xy=(width, height),
        depth_resolution_xy=(width, height),
        bundle_id="camera",
    )


def _by_units(output, width, height):
    output.register_sensor_units({"DepthMap": 1}, z_neuron_resolution=1, misc_dimensions_xyz=(width, height, 1))


def _registered(register, width, height):
    session = Session(agent_factory=_FakeAgent)
    session.configure(host="127.0.0.1", agent_name="depth_test", agent_uuid="0" * 32)
    output = BrainOutput(session)
    register(output, width, height)
    return output, session


def _area_size(session):
    spec = next(s for s in session.units() if s.unit == "DepthMap")
    return spec.options["channel_sizes"][0][1]


def _lit_voxel(session, width):
    """The (x, y, z) of the one lit value of the last write, as the core reads it."""
    channel, values = session.agent().written[-1]
    size_x, size_y, size_z = _area_size(session)
    assert len(values) == size_x * size_y * size_z
    assert values.count(1.0) == 1
    # The core's order of a grid (``coders/grid.rs``): X slowest, then Y, then Z,
    # with the channels side by side along X
    index = values.index(1.0)
    return (channel * width + index // (size_y * size_z), index // size_z % size_y, index % size_z)


def _one_pixel(height, width, row, col):
    frame = np.zeros((height, width), dtype=np.float32)
    frame[row, col] = 1.0
    return frame


@pytest.mark.parametrize("register", [_by_pair, _by_units])
@pytest.mark.parametrize("width, height", [(320, 240), (240, 320), (8, 8)])
def test_the_area_has_the_size_of_the_picture(register, width, height):
    _, session = _registered(register, width, height)
    assert _area_size(session) == (width, height, 1)


# The places are those of the colour picture (``coders/picture.rs``), written out:
# x is the column, y counts from the bottom row.
@pytest.mark.parametrize("register", [_by_pair, _by_units])
@pytest.mark.parametrize(
    "width, height, row, col, place",
    [
        (320, 240, 0, 0, (0, 239, 0)),
        (320, 240, 0, 319, (319, 239, 0)),
        (320, 240, 239, 0, (0, 0, 0)),
        (320, 240, 239, 319, (319, 0, 0)),
        (320, 240, 1, 300, (300, 238, 0)),
        (8, 8, 0, 0, (0, 7, 0)),
        (8, 8, 0, 7, (7, 7, 0)),
        (8, 8, 7, 0, (0, 0, 0)),
        (8, 8, 7, 7, (7, 0, 0)),
    ],
)
def test_a_pixel_lands_where_its_colour_does(register, width, height, row, col, place):
    output, session = _registered(register, width, height)
    plane = _one_pixel(height, width, row, col)
    for depth_map in (plane, plane[:, :, None]):
        output.write_sensor_depth_map(group=0, channel_index=0, depth_map_xy=depth_map)
        assert _lit_voxel(session, width) == place


def test_two_channels_lie_side_by_side():
    def two(output, width, height):
        output.register_sensor_units({"DepthMap": 2}, z_neuron_resolution=1, misc_dimensions_xyz=(width, height, 1))

    output, session = _registered(two, 320, 240)
    for channel, place in ((0, (300, 238, 0)), (1, (620, 238, 0))):
        output.write_sensor_depth_map(group=0, channel_index=channel, depth_map_xy=_one_pixel(240, 320, 1, 300))
        assert _lit_voxel(session, 320) == place


def test_depth_from_brightness_keeps_the_place(monkeypatch):
    output, session = _registered(_by_pair, 320, 240)
    monkeypatch.setattr(output, "write_sensor_vision_frame", lambda **kwargs: None)
    frame = np.zeros((240, 320, 3), dtype=np.uint8)
    frame[1, 300] = 255
    output.write_rgbd_tick(rgb_group=0, depth_group=0, channel_index=0, frame_rgb=frame, depth_levels=4)
    assert _lit_voxel(session, 320) == (300, 238, 0)


@pytest.mark.parametrize("register", [_by_pair, _by_units])
def test_a_depth_map_of_the_wrong_shape_is_refused(register):
    output, session = _registered(register, 320, 240)
    with pytest.raises(ValueError) as refused:
        output.write_sensor_depth_map(group=0, channel_index=0, depth_map_xy=np.zeros((320, 240), np.float32))
    assert str(refused.value) == "The depth map is 240 x 320 pixels, but depth group 0 takes 320 x 240."
