"""
Numeric Inputs

Numeric sensors (infrared).
"""

from typing import Literal, Optional
from feagi.pns.inputs.base import BaseInput

class Infrared(BaseInput):
    """
    Infrared distance sensor input.
    
    The sensor is FEAGI's ``Infrared``.
    
    Args:
        encoding: Encoding mode
        inverted: Whether to invert the reading
        min_distance: Minimum distance (cm)
        max_distance: Maximum distance (cm)
    
    Example:
        infrared = Infrared.register(encoding="absolute")
        
        while True:
            distance = read_ir_sensor()  # Your hardware API
            infrared.set_distance(distance)
            brain_input.send()
    """
    
    def __init__(
        self,
        encoding: Literal["absolute", "incremental"] = "absolute",
        inverted: bool = False,
        min_distance: float = 0.0,
        max_distance: float = 400.0
    ):
        super().__init__()
        self.encoding = encoding
        self.inverted = inverted
        self.min_distance = min_distance
        self.max_distance = max_distance
        self.channel = 0
        
        # Current distance
        self._current_distance: Optional[float] = None
    
    @classmethod
    def register(
        cls,
        encoding: Literal["absolute", "incremental"] = "absolute",
        inverted: bool = False,
        min_distance: float = 0.0,
        max_distance: float = 400.0
    ) -> 'Infrared':
        """
        Register a new infrared sensor input.
        
        Args:
            encoding: "absolute" or "incremental"
            inverted: Whether to invert the reading
            min_distance: Minimum distance (cm)
            max_distance: Maximum distance (cm)
        
        Returns:
            Infrared instance
        """
        from feagi.pns import brain_input
        
        sensor = cls(encoding, inverted, min_distance, max_distance)
        brain_input.register_input(sensor)
        return sensor
    
    def set_distance(self, distance: float):
        """
        Set current distance reading.
        
        Args:
            distance: Distance in cm
        """
        self._current_distance = distance
    
    def _unit_spec(self, group_id: int):
        from feagi.pns.session import SENSOR, UnitSpec

        return UnitSpec(SENSOR, "Infrared", group_id, 1, {"depth": 10, "frames": self.encoding})

    def _register_with_cache(self, cache, group_id: int):
        """Nothing to prepare: the value goes straight to the agent."""

    def _write_to_cache(self, session):
        if self._current_distance is None:
            return
        from feagi.pns.session import SENSOR

        value = (self._current_distance - self.min_distance) / (self.max_distance - self.min_distance)
        if value != value:  # NaN: no reading. min() would make it the maximum
            return
        value = max(0.0, min(1.0, value))
        if self.inverted:
            value = 1.0 - value
        session.set_sensor((SENSOR, "Infrared", self.group_id), 0, 0, [value])
