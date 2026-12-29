"""
Motor Outputs

Servo motors, rotary motors (DC), stepper motors, etc.
"""

import math
from typing import Literal, Mapping, Optional, Tuple, Union
from feagi.pns.outputs.base import BaseOutput

# Type hints
MotorEncoding = Literal["absolute", "incremental"]

# PositionalServo: area 0 is target, area 1 is incremental hop, area 2 is speed.
ABSOLUTE_TARGET_INCREMENTAL_SPEED = "absolute_target_incremental_speed"


class _SpeedByController:
    """The type of :data:`SPEED_BY_CONTROLLER`."""

    def __repr__(self) -> str:
        return "SPEED_BY_CONTROLLER"

    def __reduce__(self) -> str:
        return "SPEED_BY_CONTROLLER"  # A copy is the same object


#: Says that the controller limits how fast a joint moves, as the ``top_speed``
#: of :meth:`ServoMotor.register` or in ``brain_output.set_top_speeds``.
#: FEAGI then gives the whole position the brain commands at once. The
#: controller moves the joint at most at its maximum speed times
#: :meth:`ServoMotor.get_speed_0_1` (0 means stand still), stops the hardware
#: when FEAGI is lost, and reports where the joint is. Without those reports,
#: small steps of the brain go only a tenth of the range from the last position
#: told, the start position until there is a report.
SPEED_BY_CONTROLLER = _SpeedByController()

#: None (cautious), a share of the range per second, or :data:`SPEED_BY_CONTROLLER`
TopSpeed = Union[None, float, _SpeedByController]


def read_positional_servo_target_speed_snapshot(
    motor_data: Mapping[Tuple[int, int, str], float],
    *,
    group_id: int,
    channel_index: int,
) -> Tuple[Optional[float], Optional[float]]:
    """
    The servo's entry in ``brain_output.read_decoded_motor_values("positional_servo")``
    as ``(target, speed)``. The speed is what the brain's speed area asks, from 0
    (stand still) to 1, and 1 while the brain has said none. The program applies
    it. Both are None while there is no target, and the speed is None for a copy
    of the values.
    """
    target = motor_data.get((int(group_id), int(channel_index), "absolute"))
    if target is None:
        return None, None
    speed = getattr(motor_data, "speeds", {}).get((int(group_id), int(channel_index)))
    return float(target), None if speed is None else float(speed)


class ServoMotor(BaseOutput):
    """
    Servo motor output (positional servo).
    
    The motor is FEAGI's ``PositionalServo``.
    
    Args:
        range: (min_angle, max_angle) in degrees
        encoding: Encoding mode ("absolute" or "incremental")
    
    Example:
        from feagi.pns.outputs import ServoMotor
        from feagi.pns import brain_output
        
        # Register servo
        servo = ServoMotor.register(range=(0, 180))
        
        # Configure and connect
        brain_output.configure(feagi_host="localhost", agent_name="motor_control")
        brain_output.connect()
        
        # Main loop
        while True:
            brain_output.receive()
            angle = servo.get_angle()
            if angle is not None:
                set_servo_hardware(angle)  # Your hardware API
    
    Note:
        The servo reads values from FEAGI: Percentage (0-100%) for PositionalServo
        or SignedPercentage (-1.0 to 1.0) for RotaryMotor, and maps to your angle range.
    """
    
    def __init__(
        self,
        range: Tuple[float, float] = (0, 180),
        encoding: MotorEncoding = "absolute",
        gain: float = 1.0,
        unit_id: int = 0,
        channel_index: Optional[int] = None,
        z_neuron_resolution: int = 20,
        incremental_z_neuron_resolution: Optional[int] = None,
        top_speed: TopSpeed = None,
    ):
        if (
            not isinstance(z_neuron_resolution, int)
            or isinstance(z_neuron_resolution, bool)
            or z_neuron_resolution <= 0
        ):
            raise ValueError("z_neuron_resolution must be a positive integer.")
        if incremental_z_neuron_resolution is None:
            incremental_z_neuron_resolution = z_neuron_resolution
        if (
            not isinstance(incremental_z_neuron_resolution, int)
            or isinstance(incremental_z_neuron_resolution, bool)
            or incremental_z_neuron_resolution <= 0
        ):
            raise ValueError(
                "incremental_z_neuron_resolution must be a positive integer."
            )
        super().__init__(unit_id)
        self.min_angle, self.max_angle = range
        self.encoding = encoding
        self.channel = 0
        self.gain = gain  # Amplification factor for motor commands
        self.preferred_group_id = unit_id
        self.preferred_channel_index = channel_index
        self.z_neuron_resolution = z_neuron_resolution
        self.incremental_z_neuron_resolution = incremental_z_neuron_resolution
        self.top_speed = top_speed

        # Current angle (from FEAGI)
        self._current_angle: float = (self.min_angle + self.max_angle) / 2
        #: Whether that angle is one the brain commanded.
        self._commanded = False
        # Normalized speed limit in [0, 1] from the dedicated speed cortical area.
        self._current_speed_0_1: float = 0.0
        # Contract-level semantic controls used by both sim and real adapters.
        self.control_semantics: str = "normalized_position"
        # Used when only the absolute area fires in target-and-speed mode.
        self.default_speed_0_1: float = 0.2
        self.absolute_command_scale: float = 1.0
        self.incremental_command_scale: float = 1.0
        # Incremental mode uses normalized delta-per-update.
        self.incremental_step_ratio: float = 0.05
        # Diagnostics state for controller-side logging
        self._last_rx_raw_value: Optional[float] = None
        self._last_rx_value: Optional[float] = None
        self._last_rx_mode: Optional[str] = None
        # Monotonic command sequence used by controllers to detect new events.
        self._rx_command_seq: int = 0
        self._servo_inc_limit_clamp_streak: bool = False
    
    @classmethod
    def register(
        cls,
        range: Tuple[float, float] = (0, 180),
        encoding: MotorEncoding = "absolute",
        gain: float = 1.0,
        unit_id: int = 0,
        channel_index: Optional[int] = None,
        z_neuron_resolution: int = 20,
        incremental_z_neuron_resolution: Optional[int] = None,
        top_speed: TopSpeed = None,
    ) -> 'ServoMotor':
        """
        Register a new servo motor output.
        
        Args:
            range: (min_angle, max_angle) in degrees
            encoding: "absolute" or "incremental"
            gain: Amplification factor for motor commands (default: 1.0).
                Use >1.0 to amplify weak signals,
                <1.0 to dampen strong signals.
            unit_id: Cortical unit index (motor group) for this servo
            channel_index: Optional channel override within the motor group
            z_neuron_resolution: Depth of the positional-servo motor cortical area.
            top_speed: Who limits how fast the joint moves. None: FEAGI moves it
                cautiously. A number: the joint's real top speed, as a share of
                its range per second. :data:`SPEED_BY_CONTROLLER`: the
                controller limits the speed. A number FEAGI can't use is
                refused when the program connects. Registering the same servo
                again replaces this, also with None.
        
        Returns:
            ServoMotor instance
        """
        from feagi.pns import brain_output
        
        servo = cls(
            range,
            encoding,
            gain,
            unit_id,
            channel_index,
            z_neuron_resolution,
            incremental_z_neuron_resolution,
            top_speed,
        )
        brain_output.register_output(servo)
        return servo
    
    def get_angle(self) -> Optional[float]:
        """
        Get current servo angle from FEAGI.
        
        Returns:
            Angle in degrees, or None while the brain commands none: before its
            first command, and again after a pause, a lost permission or a lost
            link. Write nothing to the hardware then.
        """
        return self._current_angle if self._commanded else None

    def get_speed_0_1(self) -> float:
        """
        In ``absolute_target_incremental_speed`` mode this is the speed the
        brain asks, in ``[0, 1]``, and with :data:`SPEED_BY_CONTROLLER` too.
        Otherwise ``0.0``.
        """
        return self._current_speed_0_1
    
    def _register_with_cache(
        self,
        cache,
        group_id: int,
        channel_index: int = None,
        decoder_registered: bool = False,
    ):
        """Take the group and channel ``brain_output`` gave this motor."""
        if channel_index is not None:
            self.channel = channel_index
        self.group_id = group_id

    def _on_motor_command(
        self,
        value: float,
        command_mode: Optional[str] = None,
    ):
        """Callback invoked when FEAGI sends a motor command.

        Value may be:
        - Percentage2D (target, speed): PositionalServo target-and-speed mode
        - Percentage (0.0 to 1.0): PositionalServo uses unsigned 0-100%
        - SignedPercentage (-1.0 to 1.0): RotaryMotor uses signed
        """
        import logging
        logger = logging.getLogger(__name__)

        self._commanded = True
        target_speed_pair = self._extract_target_speed_pair(value)
        if target_speed_pair is not None:
            target_0_1, speed_0_1 = target_speed_pair
            self._last_rx_raw_value = float(target_0_1)
            self._last_rx_value = float(target_0_1)
            self._last_rx_mode = ABSOLUTE_TARGET_INCREMENTAL_SPEED
            self._current_speed_0_1 = max(0.0, min(1.0, float(speed_0_1)))
            new_angle = self.min_angle + (
                (self.max_angle - self.min_angle) * target_0_1
            )
            # Speed-only decode keeps the cached target. Do not increment the
            # motion sequence or the controller will command that pose.
            if abs(new_angle - self._current_angle) > 0.05:
                self._current_angle = new_angle
                self._rx_command_seq += 1
            logger.info(
                "[SERVO] Ch=%d target_speed target=%.4f speed=%.4f angle=%.2f",
                self.channel,
                target_0_1,
                speed_0_1,
                self._current_angle,
            )
            return
        
        # Normalize to float: support PyPercentage (0-1) or PySignedPercentage (-1 to 1)
        raw_value = value
        is_percentage = False
        if not isinstance(value, (int, float)):
            if hasattr(value, "get_as_0_1"):
                raw_value = float(value.get_as_0_1())
                is_percentage = True
            elif hasattr(value, "get_as_m1_1"):
                raw_value = float(value.get_as_m1_1())
                is_percentage = False
            else:
                raw_value = float(value)
        value = raw_value

        # Apply gain
        value = value * self.gain
        if is_percentage:
            value = max(0.0, min(1.0, value))
        else:
            value = max(-1.0, min(1.0, value))

        center = (self.min_angle + self.max_angle) / 2.0
        half_range = (self.max_angle - self.min_angle) / 2.0
        
        # For PositionalServo: The Rust decoder outputs different value ranges:
        # - Incremental: 0.0-1.0 with 0.5 as neutral (from incremental cortical area)
        # - Absolute: 0.0-1.0 as position (from absolute cortical area)
        # Use command_mode if provided, otherwise use self.encoding
        effective_mode = command_mode if command_mode is not None else self.encoding
        # Incremental cortical output is 0..1 with 0.5 neutral. BrainOutput passes plain
        # floats (no PyPercentage); Rust callbacks use PyPercentage (is_percentage True).
        # Plain floats in [0, 1] must use the same neutral semantics, not signed delta=value*step.
        inc_neutral_01 = False
        if effective_mode == "incremental":
            inc_neutral_01 = (
                is_percentage
                or command_mode == "incremental"
                or (command_mode is None and 0.0 <= value <= 1.0)
            )
        # Persist latest RX for controller-side diagnostics.
        self._last_rx_raw_value = float(raw_value)
        self._last_rx_value = float(value)
        self._last_rx_mode = effective_mode
        self._rx_command_seq += 1

        # Apply contract-defined scaling only for incremental updates.
        # Absolute mode is treated as a direct fixed-position target.
        if effective_mode == "incremental":
            scale = max(0.0, float(self.incremental_command_scale))
            if inc_neutral_01:
                value = 0.5 + ((value - 0.5) * scale)
                value = max(0.0, min(1.0, value))
            else:
                value = max(-1.0, min(1.0, value * scale))
        
        old_angle = self._current_angle
        
        if effective_mode == "incremental":
            step = half_range * self.incremental_step_ratio
            if inc_neutral_01:
                delta = (value - 0.5) * 2.0 * step
            else:
                delta = value * step
            next_angle = old_angle + delta
            clamped = max(
                self.min_angle,
                min(self.max_angle, next_angle),
            )
            if abs(next_angle - clamped) > 1e-6:
                if not self._servo_inc_limit_clamp_streak:
                    logger.warning(
                        "[SERVO] Ch=%s incremental command has no effect: angle would be %.2f "
                        "but servo range is [%.2f, %.2f] (integrated angle already at that limit). "
                        "FEAGI 0..1 uses 0.5 neutral — use activity below 0.5 to decrease or above "
                        "0.5 to increase. Restart the bridge to reset integrated angle to mid-range.",
                        self.channel,
                        next_angle,
                        self.min_angle,
                        self.max_angle,
                    )
                self._servo_inc_limit_clamp_streak = True
            else:
                self._servo_inc_limit_clamp_streak = False
            self._current_angle = clamped
        else:
            if is_percentage:
                self._current_angle = self.min_angle + (self.max_angle - self.min_angle) * value
            else:
                self._current_angle = center + (value * half_range)

        logger.debug(
            "[SERVO] Ch=%d, raw=%.4f, value=%.4f, mode=%s, "
            "old_angle=%.2f, new_angle=%.2f, delta=%.4f",
            self.channel, raw_value, value, effective_mode,
            old_angle, self._current_angle, self._current_angle - old_angle,
        )

    @staticmethod
    def _extract_target_speed_pair(value: object) -> Optional[Tuple[float, float]]:
        """Return ``(target_0_1, speed_0_1)`` when ``value`` is a Percentage2D pair."""
        component_a = getattr(value, "a", None)
        component_b = getattr(value, "b", None)
        if component_a is None or component_b is None:
            return None
        if hasattr(component_a, "get_as_0_1") and hasattr(component_b, "get_as_0_1"):
            return float(component_a.get_as_0_1()), float(component_b.get_as_0_1())
        return None

    def _read_from_cache(self, cache):
        """No longer needed - callbacks handle updates"""
        pass


class RotaryMotor(BaseOutput):
    """
    Rotary motor (DC motor) output.
    
    The motor is FEAGI's ``RotaryMotor``.
    
    Args:
        encoding: Encoding mode
        bidirectional: True if the motor can reverse (speed from -1 to 1). False for a
            one-way motor, such as a pump or fan (speed from 0 to 1). A one-way motor
            stops on a zero or reverse command.
    
    Example:
        motor_left = RotaryMotor.register(bidirectional=True)
        motor_right = RotaryMotor.register(bidirectional=True)
        
        while True:
            brain_output.receive()
            left_speed = motor_left.get_speed()   # -1.0 to 1.0
            right_speed = motor_right.get_speed()
            set_motor_speeds(left_speed, right_speed)
    """
    
    def __init__(
        self,
        encoding: MotorEncoding = "absolute",
        bidirectional: bool = True,
        unit_id: int = 0,
        channel_index: Optional[int] = None,
    ):
        super().__init__(unit_id)
        self.encoding = encoding
        self.bidirectional = bidirectional
        self.channel = 0
        self.preferred_group_id = unit_id
        self.preferred_channel_index = channel_index
        # Contract-level semantic controls used by both sim and real adapters.
        self.control_semantics: str = "normalized_velocity"
        self.absolute_command_scale: float = 1.0
        self.incremental_command_scale: float = 1.0
        
        # Current speed (from FEAGI)
        # Range: -1.0 to 1.0 if bidirectional, 0.0 to 1.0 if not
        self._current_speed: float = 0.0
        # Diagnostics state for controller-side logging
        self._last_rx_raw_value: Optional[float] = None
        self._last_rx_value: Optional[float] = None
        self._last_rx_mode: Optional[str] = None
        # Monotonic command sequence used by controllers to detect new events.
        self._rx_command_seq: int = 0
    
    @classmethod
    def register(
        cls,
        encoding: MotorEncoding = "absolute",
        bidirectional: bool = True,
        unit_id: int = 0,
        channel_index: Optional[int] = None,
    ) -> 'RotaryMotor':
        """
        Register a new rotary motor output.
        
        Args:
            encoding: "absolute" or "incremental"
            bidirectional: True if the motor can reverse (speed from -1 to 1). False for
                a one-way motor, such as a pump or fan (speed from 0 to 1). A one-way
                motor stops on a zero or reverse command.
            unit_id: Cortical unit index (motor group) for this motor
            channel_index: Optional channel override within the motor group
        
        Returns:
            RotaryMotor instance
        """
        from feagi.pns import brain_output
        
        motor = cls(encoding, bidirectional, unit_id, channel_index)
        brain_output.register_output(motor)
        return motor
    
    def get_speed(self) -> float:
        """
        Get current motor speed from FEAGI.
        
        Returns:
            Speed: -1.0 to 1.0 (bidirectional) or 0.0 to 1.0 (unidirectional)
        """
        return self._current_speed
    
    def _register_with_cache(
        self,
        cache,
        group_id: int,
        channel_index: int = None,
        decoder_registered: bool = False,
    ):
        """Take the group and channel ``brain_output`` gave this motor."""
        if channel_index is not None:
            self.channel = channel_index
        self.group_id = group_id

    def _on_motor_command(
        self,
        value: float,
        command_mode: Optional[str] = None,
    ):
        """Callback invoked when FEAGI sends a motor command"""
        raw_value = value
        if not isinstance(value, (int, float)):
            if hasattr(value, "get_as_m1_1"):
                raw_value = float(value.get_as_m1_1())
            elif hasattr(value, "get_as_0_1"):
                raw_value = (float(value.get_as_0_1()) * 2.0) - 1.0
            else:
                raw_value = float(value)
        raw_value = float(raw_value)
        effective_mode = command_mode if command_mode is not None else self.encoding
        scale = (
            max(0.0, float(self.incremental_command_scale))
            if effective_mode == "incremental"
            else max(0.0, float(self.absolute_command_scale))
        )
        product = raw_value * scale
        if math.isnan(product):
            product = 0.0  # Not a number: stand still
        scaled_value = max(-1.0, min(1.0, product))
        self._last_rx_raw_value = raw_value
        self._last_rx_value = scaled_value
        self._last_rx_mode = effective_mode
        self._rx_command_seq += 1

        # Value is signed percentage (-1.0 to 1.0)
        if self.bidirectional:
            self._current_speed = scaled_value  # Already -1.0 to 1.0
        else:
            self._current_speed = max(0.0, scaled_value)  # Stands still for reverse
    
    def _read_from_cache(self, cache):
        """No longer needed - callbacks handle updates"""
        pass

