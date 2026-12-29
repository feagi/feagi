"""
The image processing of the earlier SDK, in front of the agent.

Frames go into a private ``ConnectorAgent``, which resizes, filters and cuts them
into the nine gaze areas as before. It never connects anywhere: what it would
have sent is turned back into one picture per area and given to the agent.
"""

from __future__ import annotations

import base64
import os
from typing import Any, Set, Tuple

from feagi.pns.session import SENSOR, Session

#: The first four bytes of the ids the processor writes, and the unit each stands for.
_UNIT_OF_PREFIX = {b"iimg": "SimpleVision", b"isvi": "SegmentedVision"}

# The processor wants a descriptor, which nothing ever sees.
_DESCRIPTOR = base64.b64encode(
    b"\0" * 4 + b"neuraville".ljust(20, b"\0") + b"vision".ljust(20, b"\0") + (1).to_bytes(4, "little")
).decode()


class VisionProcessor:
    def __init__(self, session: Session) -> None:
        import feagi_python_ffi as frpl

        self._frpl = frpl
        self._session = session
        given = os.environ.get("FEAGI_AGENT_DESCRIPTOR_B64")
        os.environ["FEAGI_AGENT_DESCRIPTOR_B64"] = given or _DESCRIPTOR
        try:
            #: The private ``ConnectorAgent``. Cameras register and write here.
            self.cache: Any = frpl.connector_core.ConnectorAgent()
        finally:
            # It must not become the agent's name
            if given is None:
                del os.environ["FEAGI_AGENT_DESCRIPTOR_B64"]
        self._written: Set[Tuple[str, int]] = set()

    def written(self, unit: str, group: int) -> None:
        """A frame of this unit waits for the next :meth:`flush`."""
        self._written.add((unit, int(group)))

    def flush(self) -> None:
        """Give the agent the pictures of every unit that got a new frame."""
        if not self._written:
            return
        import numpy as np

        self.cache.sensors_encode_cached_sensor_data_to_bytes()
        container = self._frpl.data_serialization.FeagiByteContainer()
        container.load_bytes_and_verify(bytes(self.cache.sensors_read_bytes()))
        areas = {}
        if container.number_contained_structures:
            for cortical_id, arrays in container.try_create_new_struct_from_index(0).iter_full():
                raw = base64.b64decode(cortical_id)
                unit = _UNIT_OF_PREFIX.get(raw[:4])
                if unit is not None:
                    # Byte 4 is 9 + 16 * area, byte 6 the group
                    areas[(unit, raw[6], (raw[4] - 9) // 16)] = arrays
        for unit, group in sorted(self._written):
            key = (SENSOR, unit, group)
            for area in range(1 if unit == "SimpleVision" else 9):
                shape = self._session.shape(key, area)
                if shape is None:
                    # FEAGI is being connected: this picture is dropped, like every sensor value then
                    break
                picture = np.zeros((shape["height"], shape["width"], shape["colours"]), np.uint8)
                voxels = areas.get((unit, group, area))
                if voxels is not None:
                    x, y, z, strength = voxels
                    # A picture's rows run from the top, the brain's Y from the bottom
                    picture[shape["height"] - 1 - y, x, z] = strength.astype(np.uint8)
                self._session.set_picture(key, area, 0, picture.tobytes())
        self._written.clear()


def register_simple(cache: Any, group: int, size: Tuple[int, int]) -> None:
    """One colour picture, the size the frames are written in."""
    import feagi_python_ffi as frpl

    descriptors = frpl.connector_core.data_types.descriptors
    properties = descriptors.ImageFrameProperties(
        descriptors.ImageXYResolution(*size), descriptors.ColorSpace.Gamma, descriptors.ColorChannelLayout.RGB
    )
    cache.sensor_Vision_register(
        group=group,
        number_channels=1,
        frame_change_handling=frpl.data_structures.genomic.cortical_area.FrameChangeHandling.Absolute(),
        image_properties=properties,
    )


def register_segmented(cache: Any, group: int, size: Tuple[int, int], peripheral: Tuple[int, int]) -> None:
    """A 128x128 colour centre and eight grey surroundings, gaze in the middle."""
    import feagi_python_ffi as frpl

    descriptors = frpl.connector_core.data_types.descriptors
    data_types = frpl.connector_core.data_types
    resolutions = descriptors.SegmentedXYImageResolutions.create_with_same_sized_peripheral(
        descriptors.ImageXYResolution(128, 128), descriptors.ImageXYResolution(*peripheral)
    )
    segmented = descriptors.SegmentedImageFrameProperties(
        resolutions,
        descriptors.ColorChannelLayout.RGB,
        descriptors.ColorChannelLayout.GrayScale,
        descriptors.ColorSpace.Gamma,
    )
    pct = data_types.Percentage.new_from_0_1
    cache.sensor_SegmentedVision_register(
        group=group,
        number_channels=1,
        frame_change_handling=frpl.data_structures.genomic.cortical_area.FrameChangeHandling.Absolute(),
        input_image_properties=descriptors.ImageFrameProperties(
            descriptors.ImageXYResolution(*size), descriptors.ColorSpace.Gamma, descriptors.ColorChannelLayout.RGB
        ),
        segmented_image_properties=segmented,
        initial_gaze=data_types.GazeProperties(data_types.Percentage2D(pct(0.5), pct(0.5)), pct(1.0)),
    )


def write(processor: VisionProcessor, mode: str, group: int, channel: int, frame: Any) -> None:
    """Write an RGB frame ``(H, W, 3)`` for a unit registered as ``simple`` or ``segmented``."""
    data_types = processor._frpl.connector_core.data_types
    image = data_types.ImageFrame.new_from_array(
        frame, data_types.descriptors.ColorSpace.Gamma, data_types.descriptors.MemoryOrderLayout.HeightsWidthsChannels
    )
    if mode == "simple":
        processor.cache.sensor_vision_write(group=group, channel_index=channel, data=image)
        processor.written("SimpleVision", group)
    else:
        processor.cache.sensor_segmented_vision_write(group=group, channel_index=channel, data=image)
        processor.written("SegmentedVision", group)
