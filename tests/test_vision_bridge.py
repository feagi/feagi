"""Segmented vision: the real image processing in front of a fake agent."""

import base64

import numpy as np
import pytest

pytest.importorskip("feagi_python_ffi.agent")

from feagi.pns import session as session_module  # noqa: E402
from tests.test_agent_session import FakeAgent, _output  # noqa: E402

_SIZES = [(128, 128, 3) if area == 4 else (32, 32, 1) for area in range(9)]


def test_a_picture_is_cut_into_the_nine_gaze_areas():
    pictures = {}

    class PictureAgent(FakeAgent):
        def shape(self, unit, area):
            width, height, colours = _SIZES[area]
            return {"kind": "picture", "width": width, "height": height, "colours": colours, "channels": 1}

        def set_sensor_picture(self, unit, area, channel, picture):
            pictures[area] = picture

    output = _output(session_module.Session(PictureAgent))
    output.register_vision_groups([("camera", 320, 240, 3, "vision", 0)])
    output.connect()
    frame = np.zeros((240, 320, 3), dtype=np.uint8)
    frame[:60, :80] = 255  # A bright top left corner
    output.write_sensor_vision_frame(group=0, channel_index=0, frame_rgb=frame)
    output.flush_sensory_bytes()

    assert sorted(pictures) == list(range(9))
    for area, (width, height, colours) in enumerate(_SIZES):
        assert len(pictures[area]) == width * height * colours
    # Areas run from the bottom row to the top one: 6 is the top left, 2 the bottom right
    assert any(pictures[6])
    assert [area for area in (0, 1, 2, 5, 8) if any(pictures[area])] == []

    # The voxels the pictures are made from lie inside their areas
    processor = output._vision_processor
    container = processor._frpl.data_serialization.FeagiByteContainer()
    container.load_bytes_and_verify(bytes(processor.cache.sensors_read_bytes()))
    for cortical_id, (x, y, z, _) in container.try_create_new_struct_from_index(0).iter_full():
        width, height, colours = _SIZES[(base64.b64decode(cortical_id)[4] - 9) // 16]
        assert all(x < width) and all(y < height) and all(z < colours)


@pytest.mark.parametrize("register", ["register_simple_vision_groups", "register_vision_groups"])
def test_a_picture_of_the_wrong_size_is_refused_in_plain_words(register):
    output = _output(session_module.Session(FakeAgent))
    getattr(output, register)([("camera", 320, 240, 3, "vision", 0)])
    with pytest.raises(ValueError) as refused:
        output.write_sensor_vision_frame(group=0, channel_index=0, frame_rgb=np.zeros((200, 100, 3), np.uint8))
    assert str(refused.value) == (
        "The picture is 100 x 200 pixels, but camera group 0 takes 320 x 240. Resize the picture to 320 x 240."
    )
