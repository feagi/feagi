"""
Smart IMU (orientation quaternion) sensory input.

The sensor is FEAGI's ``SmartImu``.
Quaternion convention for writes: ``(w, x, y, z)`` unit quaternion with each
component in ``[-1, 1]``, consistent with ``BrainOutput.write_sensor_smart_imu``.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

from feagi.pns.inputs.base import BaseInput


class SmartImu(BaseInput):
    """
    Smart IMU input: a single orientation quaternion per channel.

    Use :meth:`set_quaternion_ros_pose` with ``geometry_msgs/msg/Quaternion``
    fields ``x, y, z, w`` (ROS ordering); values are normalized and converted
    internally to ``(w, x, y, z)`` for the cache.
    """

    def __init__(self, channel_index: int = 0) -> None:
        super().__init__()
        self.channel_index = int(channel_index)
        self._quat_wxyz: Optional[Tuple[float, float, float, float]] = None

    @classmethod
    def register(cls, *, group_id: int, channel_index: int = 0) -> SmartImu:
        """
        Register a Smart IMU sensory group with the global ``brain_input``.

        Args:
            group_id: Cortical / cache group id (from genome / connector mapping).
            channel_index: Channel within the group (0-based).
        """
        from feagi.pns import brain_input

        sensor = cls(channel_index=channel_index)
        brain_input.register_input(sensor, group_id=int(group_id))
        return sensor

    def set_quaternion_ros_pose(self, x: float, y: float, z: float, w: float) -> None:
        """
        Set orientation from a ROS ``geometry_msgs/Quaternion`` (x,y,z,w).

        Non-finite or near-zero norm quaternions clear the pending sample so
        :meth:`_write_to_cache` skips until a valid pose arrives.
        """
        normed = _normalize_quaternion_xyzw(float(x), float(y), float(z), float(w))
        self._quat_wxyz = normed

    def _unit_spec(self, group_id: int):
        from feagi.pns.session import SENSOR, UnitSpec

        channels = max(1, self.channel_index + 1)
        return UnitSpec(SENSOR, "SmartImu", group_id, channels, {"depth": 10})

    def _register_with_cache(self, cache: object, group_id: int) -> None:
        """Nothing to prepare: the values go straight to the agent."""

    def _write_to_cache(self, session: object) -> None:
        if self._quat_wxyz is None:
            return
        from feagi.pns.session import SENSOR

        session.set_sensor((SENSOR, "SmartImu", self.group_id), 0, self.channel_index, list(self._quat_wxyz))


def _normalize_quaternion_xyzw(
    x: float,
    y: float,
    z: float,
    w: float,
) -> Optional[Tuple[float, float, float, float]]:
    """Return ``(w, x, y, z)`` unit quaternion or ``None`` if invalid."""
    for v in (x, y, z, w):
        if not math.isfinite(v):
            return None
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return None
    x, y, z, w = x / n, y / n, z / n, w / n
    return (w, x, y, z)
