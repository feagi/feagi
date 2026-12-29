"""
FEAGI Agent Framework

- BaseAgent: Abstract base class for agents
- VideoStreamAgent: Sends a video file to FEAGI
- BluetoothRobot: A robot reached over Bluetooth
"""

from feagi.agent.base import BaseAgent
from feagi.agent.video import VideoStreamAgent

__all__ = ["BaseAgent", "VideoStreamAgent"]

# Optional Bluetooth support
try:
    from feagi.agent.bluetooth import BluetoothRobot
    __all__.append("BluetoothRobot")
except ImportError:
    BluetoothRobot = None

