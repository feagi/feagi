"""
FEAGI Outputs

All data targets that receive from FEAGI.
"""

from feagi.pns.outputs.base import BaseOutput
from feagi.pns.outputs.motor import SPEED_BY_CONTROLLER, ServoMotor, RotaryMotor

__all__ = [
    "BaseOutput",
    "ServoMotor",
    "SPEED_BY_CONTROLLER",
    "RotaryMotor",
]

