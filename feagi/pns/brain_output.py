"""
FEAGI Brain Output Manager

What a program reads from the brain, and the sensor values it writes on the same
connection. The connection, what a motor gives and when a body may move are
FEAGI's agent library (see :mod:`feagi.pns.session`); this module keeps the SDK's
names for them.
"""

from __future__ import annotations

import logging
import math
import sys
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Literal, Optional, Tuple

from feagi.pns import session as _session_module
from feagi.pns.session import MOTOR, SENSOR, UnitSpec, not_supported, warn_no_effect

if TYPE_CHECKING:
    from feagi.pns.outputs.motor import TopSpeed
    from feagi.pns.observability.monitor import Monitor
    from feagi.pns.outputs.base import BaseOutput

logger = logging.getLogger("feagi.pns.brain_output")
if not logger.handlers:
    handler = logging.StreamHandler(sys.stdout)
    handler.setFormatter(logging.Formatter("[%(asctime)s] %(message)s", datefmt="%Y-%m-%d %H:%M:%S"))
    logger.addHandler(handler)
    logger.setLevel(logging.INFO)
    logger.propagate = False

#: The DepthMap sensory area is one layer; depth rides on each pixel's potential.
DEPTH_MAP_LAYERS = 1

#: The SDK's names of the sensor units, and the core's.
_SENSOR_UNITS = {
    "Vision": "SimpleVision",
    "RawIMU": "RawImu",
    "SmartIMU": "SmartImu",
    "Proximity": "Proximity",
    "Servo": "ServoEncoder",
    "Shock": "Shock",
    "Force": "Force",
    "MiscData": "MiscInput",
    "DepthMap": "DepthMap",
    "CartesianPosition": "CartesianPosition",
    "AudioInput": "AudioInput",
}

#: The core's motor units, and the names this SDK reports them under.
_MOTOR_NAMES = {
    "RotaryMotor": "rotary_motor",
    "PositionalServo": "positional_servo",
    "Muscle": "muscle",
    "MiscOutput": "misc_data",
}
_POINTERS = {"SpatialPointer": "spatial_pointer", "AngularPointer": "angular_pointer"}


class _Percentage:
    """A value from 0 to 1, as the output classes take a servo position."""

    def __init__(self, value: float) -> None:
        self._value = value

    def get_as_0_1(self) -> float:
        return self._value


class _ServoValues(dict):
    """The decoded servo values, which also carry the speeds without a key of their own."""

    speeds: Dict[Tuple[int, int], float] = {}


class BrainOutput:
    """
    Global brain output manager. Use the module-level ``brain_output``.

    A body moves only after :meth:`allow_motion`, which a person decides.

    Example:
        from feagi.pns import brain_output
        from feagi.pns.outputs import ServoMotor

        brain_output.configure(feagi_host="localhost", agent_name="servo_arm")
        servo = ServoMotor.register(range=(0, 180))
        brain_output.connect()
        brain_output.set_servo_start_positions({(0, 0): 90.0})
        input("Press Enter to let the brain move the body")
        brain_output.allow_motion()
        while True:
            brain_output.receive()
            angle = servo.get_angle()
            if angle is not None:  # None: the brain commands nothing
                print(angle)  # here: move your hardware
        """

    def __init__(self, session: Optional[_session_module.Session] = None) -> None:
        self._given_session = session
        self._vision_processor: Any = None
        self._vision_modes: Dict[int, Literal["simple", "segmented"]] = {}
        #: group -> (width, height) of the pictures it takes
        self._vision_sizes: Dict[int, Tuple[int, int]] = {}
        self._monitors: List["Monitor"] = []
        self._connected = False
        self._timeout_s = 15.0
        self._outputs: List["BaseOutput"] = []
        #: group -> the ``AudioSpectrumProperties`` of an AudioOutput unit
        self._audio_outputs: Dict[int, Any] = {}
        self._next_channel: Dict[Tuple[str, int], int] = {}
        self._position_source: Optional[Tuple[Callable[[], Dict], str]] = None
        #: (group, channel) of the servos whose position was refused and said so
        self._refused_positions: set = set()
        self._forget_motor_values()

    def _stop_rotary(self, output: Any) -> None:
        """Set the speed to 0."""
        output._on_motor_command(0.0, "absolute")
        output._current_speed = 0.0

    def _forget_motor_values(self) -> None:
        # No earlier speed stays on a motor over a disconnect or a new connection
        from feagi.pns.outputs.motor import RotaryMotor

        for output in getattr(self, "_outputs", []):
            if isinstance(output, RotaryMotor) and output.get_speed() != 0.0:
                self._stop_rotary(output)
        #: (unit, group, channel) -> the speed or activation handed on last
        self._handed: Dict[Tuple[str, int, int], float] = {}
        self._seen_burst = -1
        #: (unit, group, channel, mode) -> value, of the last :meth:`receive`.
        self._decoded: Dict[Tuple[str, int, int, str], float] = {}
        #: (group, channel) -> the speed of every servo that has a position
        self._servo_speeds: Dict[Tuple[int, int], float] = {}
        #: (unit, group) -> the values the library gave last, by channel.
        self._held: Dict[Tuple[str, int], Any] = {}
        #: (group, channel) -> the volume handed on last
        self._handed_volumes: Dict[Tuple[int, int], Any] = {}
        self._servo_given: Dict[Tuple[int, int], float] = {}
        self._pointer_given: Dict[Tuple[str, int, int], float] = {}
        for output in getattr(self, "_outputs", []):
            if hasattr(output, "_commanded"):
                output._commanded = False
        self._misc_frame: Dict[Tuple[int, int], Any] = {}
        #: (group, channel) of the picture outputs the brain has given a picture
        self._pictured: set = set()
        self._pictured_of = -1

    @property
    def _session(self) -> _session_module.Session:
        return self._given_session or _session_module.session

    # -- connection ------------------------------------------------------

    def configure(
        self,
        agent_id: Optional[str] = None,
        *,
        feagi_host: str,
        feagi_port: Optional[int] = None,
        feagi_connection_timeout_ms: Optional[int] = None,
        feagi_registration_retries: Optional[int] = None,
        feagi_registration_port: Optional[int] = None,
        feagi_sensory_port: Optional[int] = None,
        feagi_motor_port: Optional[int] = None,
        transport: Optional[str] = None,
        feagi_heartbeat_interval_s: Optional[float] = None,
        feagi_api_port: Optional[int] = None,
        feagi_http_timeout_s: Optional[float] = None,
        auth_token_b64: Optional[str] = None,
        vision_unit: Optional[tuple] = None,
        vision_units: Optional[list] = None,
        agent_uuid: Optional[str] = None,
        agent_name: Optional[str] = None,
    ) -> None:
        """
        Say where FEAGI is.

        Args:
            agent_id: Base64 AgentDescriptor. Its name is what FEAGI shows.
            feagi_host: FEAGI's hostname or IP address.
            feagi_port: FEAGI's port for agents (default 7446).
            feagi_connection_timeout_ms: With ``feagi_registration_retries``,
                how long :meth:`connect` waits.
            agent_uuid: Leave it out. An ID is made at the first start, saved on this computer
                and reused. Pass one only if another tool already keeps an ID for this program.
            agent_name: This program's name. FEAGI finds the program's cortical areas by it, so
                keep it the same: a new name gets new, empty areas. Use a different name for
                each program on this computer, or they delete each other's areas.

        The other arguments are those of the earlier FEAGI and have no effect.
        """
        if not feagi_host:
            raise ValueError("feagi_host must be provided (no defaults in safety mode).")
        warn_no_effect(
            logger,
            feagi_registration_port=feagi_registration_port,
            feagi_sensory_port=feagi_sensory_port,
            feagi_motor_port=feagi_motor_port,
            transport=transport,
            feagi_heartbeat_interval_s=feagi_heartbeat_interval_s,
            auth_token_b64=auth_token_b64,
        )
        if feagi_connection_timeout_ms:
            self._timeout_s = feagi_connection_timeout_ms / 1000.0 * max(1, feagi_registration_retries or 1)
        self._session.configure(
            host=feagi_host,
            port=feagi_port,
            name=_session_module.agent_name_of(agent_id) or None,
            agent_uuid=agent_uuid,
            agent_name=agent_name,
        )
        units = list(vision_units or [])
        if vision_unit is not None:
            units.append(vision_unit)
        if units:
            self.register_vision_groups(units)

    def configure_from_args(self, args: Any, *, transport: Optional[str] = None) -> None:
        """Configure from a parser that called ``feagi.agent.args.add_feagi_connection_args``."""
        self.configure(
            agent_id=getattr(args, "agent_id", None),
            feagi_host=args.ip,
            feagi_port=getattr(args, "feagi_port", None),
        )

    def connect(self) -> None:
        """Register with FEAGI. Raises ``RuntimeError`` when FEAGI does not take it."""
        self._forget_motor_values()
        self._session.join("output", self._timeout_s)
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False
        self._session.leave("output")
        self._forget_motor_values()

    def reconnect(self, reason: Optional[str] = None) -> None:
        """Register anew. Motion has to be allowed again afterwards."""
        logger.info("[RECONNECT] Registering with FEAGI again (reason=%s)", reason)
        self._forget_motor_values()
        self._session.disconnect()
        self.connect()

    def readvertise_device_registrations(self) -> None:
        """
        Apply a changed FEAGI address or agent UUID while connected. Sensors and motors stay
        the same. If nothing changed, it doesn't reconnect.
        """
        if self._connected:
            self._forget_motor_values()
            self._session.connect(self._timeout_s)

    def is_connected(self) -> bool:
        return self._connected

    def is_registered(self) -> bool:
        """True while FEAGI holds the registration."""
        return self._session.is_connected

    # -- motion ------------------------------------------------------------

    def set_device_registration_enricher(self, enricher: Any) -> None:
        """Kept so that a program starts. FEAGI takes the registration from the units themselves."""
        warn_no_effect(logger, set_device_registration_enricher=enricher)

    def allow_motion(self) -> bool:
        """
        Let the brain move the body. Call this only after a person says yes. Call it again after each new connection
        to FEAGI. The permission stays over a short gap, unless stop_without_brain() is on. Returns False when no
        brain is running.
        """
        return self._session.allow_motion()

    def may_move(self) -> bool:
        """
        Whether the brain may move the body now. It stays True over a short gap. To check that FEAGI is there, use
        is_registered().
        """
        return self._session.may_move()

    def stop_without_brain(self, seconds: float = 0.5) -> None:
        """
        Stop the motors when the brain can't be heard for this long. Off until you call it. After such a stop, and
        after calling this, a person has to allow motion again. For 0.5 seconds or less, the brain needs at least 6
        neural steps a second. For a longer time, it needs at least 3 neural steps in that time.
        """
        self._session.stop_without_brain(seconds)

    def is_brain_too_slow(self) -> bool:
        """True if the brain is too slow for the stop_without_brain() time. False doesn't prove it is fast enough."""
        return self._session.is_brain_too_slow()

    def set_servo_start_positions(self, positions: Dict[Tuple[int, int], float], units: str = "native") -> None:
        """
        Say where servos are, keyed ``(group, channel)``, after :meth:`connect`.
        ``native`` is the range of the ``ServoMotor`` registered on the channel,
        and 0 to 1 where there is none. A wrong position makes the servo jump.
        """
        for (group, channel), value in positions.items():
            key = (MOTOR, "PositionalServo", int(group))
            self._session.set_start_position(key, int(channel), self._position_0_1(group, channel, value, units))

    def set_position_source(self, source: Optional[Callable[[], Dict]], units: str = "native") -> None:
        """
        ``source()`` gives ``{(group, channel): position}`` of the servos as they
        are now. :meth:`receive` asks it and tells the agent. Units as in
        :meth:`set_servo_start_positions`.
        """
        self._check_units(units)
        self._position_source = None if source is None else (source, units)

    @staticmethod
    def _check_units(units: str) -> None:
        if units not in ("native", "0_1"):
            raise ValueError("units must be 'native' or '0_1'.")

    def _position_0_1(self, group: int, channel: int, value: float, units: str) -> float:
        self._check_units(units)
        output = self._output_at("positional_servo", int(group), int(channel))
        position = float(value)
        if units == "native" and output is not None:
            position = (position - output.min_angle) / (output.max_angle - output.min_angle)
        return position

    # -- registration -------------------------------------------------------

    def register_sensor_units(
        self,
        unit_channel_counts: Dict[str, int],
        *,
        z_neuron_resolution: int,
        group_index_start: int = 0,
        image_resolution_xy: Tuple[int, int] = (32, 32),
        misc_dimensions_xyz: Tuple[int, int, int] = (1, 1, 1),
        frame_change_handling: Literal["absolute", "incremental"] = "absolute",
        audio_sample_rate_hz: int = 16000,
        audio_window_size: int = 1024,
        audio_hop_size: int = 512,
        audio_phase_steps: int = 16,
        audio_magnitude_floor_db: int = -80,
        audio_magnitude_ceiling_db: int = 0,
        percentage_neuron_positioning: Literal["linear", "fractional"] = "linear",
    ) -> Dict[str, int]:
        """
        Register sensors.

        Args:
            unit_channel_counts: Unit name to number of channels. Names:
                ``Vision``, ``RawIMU``, ``SmartIMU``, ``Proximity``, ``Servo``,
                ``Shock``, ``Force``, ``MiscData``, ``DepthMap``,
                ``CartesianPosition``, ``AudioInput``.
            z_neuron_resolution: Depth of the areas of the number sensors.
            group_index_start: Group of the first unit; units are numbered in
                the order of their names.
            image_resolution_xy: Width and height of ``Vision`` frames.
            misc_dimensions_xyz: Size of a ``MiscData`` channel, and of a
                ``DepthMap`` (width, height, 1).
            frame_change_handling: ``absolute`` or ``incremental``.
            percentage_neuron_positioning: ``linear`` or ``fractional``.

        The ``audio_*`` arguments give the columns and phase steps of ``AudioInput``.
        ``incremental`` sensors give each value once; audio is always ``absolute``.

        Returns:
            Unit name to group.
        """
        if z_neuron_resolution <= 0:
            raise ValueError("z_neuron_resolution must be > 0.")
        if group_index_start < 0:
            raise ValueError("group_index_start must be >= 0.")
        frames = str(frame_change_handling).strip().lower()
        if frames not in ("absolute", "incremental"):
            raise ValueError("frame_change_handling must be 'absolute' or 'incremental'.")
        placement = str(percentage_neuron_positioning).strip().lower()
        if placement not in ("linear", "fractional"):
            raise ValueError("percentage_neuron_positioning must be 'linear' or 'fractional'.")

        groups: Dict[str, int] = {}
        for index, name in enumerate(sorted(unit_channel_counts)):
            group = int(group_index_start) + index
            channels = int(unit_channel_counts[name])
            if channels <= 0:
                continue
            if name not in _SENSOR_UNITS:
                raise ValueError(f"Unsupported sensory unit '{name}'. Supported units: {sorted(_SENSOR_UNITS)}")
            if name == "AudioInput":
                properties = self._audio_properties(
                    audio_sample_rate_hz,
                    audio_window_size,
                    audio_hop_size,
                    audio_phase_steps,
                    audio_magnitude_floor_db,
                    audio_magnitude_ceiling_db,
                )
                size = (properties.bin_count, properties.phase_steps, 1)
                self._session.add_unit(
                    UnitSpec(SENSOR, "AudioInput", group, channels, {"channel_sizes": [(0, size)]})
                )
                groups[name] = group
                continue
            if name == "Vision":
                width, height = (int(v) for v in image_resolution_xy)
                self.register_simple_vision_groups(
                    [("camera", width, height, 3, "vision", group)], channels=channels
                )
                groups[name] = group
                continue
            options: Dict[str, Any] = {"frames": frames}
            if name in ("MiscData", "DepthMap"):
                width, height, depth = (int(v) for v in misc_dimensions_xyz)
                if name == "DepthMap":
                    depth = DEPTH_MAP_LAYERS
                options["channel_sizes"] = [(0, (width, height, depth))]
            else:
                options["depth"] = int(z_neuron_resolution)
                options["placement"] = placement
            self._session.add_unit(UnitSpec(SENSOR, _SENSOR_UNITS[name], group, channels, options))
            groups[name] = group
        return groups

    def register_rgbd_sensor_pair(
        self,
        *,
        rgb_group: int,
        depth_group: int,
        rgb_resolution_xy: Tuple[int, int],
        depth_resolution_xy: Tuple[int, int],
        bundle_id: str,
        bundle_type: str = "rgbd_camera",
        frame_change_handling: Literal["absolute", "incremental"] = "absolute",
    ) -> Dict[str, int]:
        """Register one RGB-D camera as a Vision and a DepthMap unit (one layer deep)."""
        if rgb_group < 0 or depth_group < 0:
            raise ValueError("rgb_group and depth_group must be >= 0.")
        if not bundle_id or not bundle_id.strip():
            raise ValueError("bundle_id must be a non-empty string.")
        if not bundle_type or not bundle_type.strip():
            raise ValueError("bundle_type must be a non-empty string.")
        width, height = (int(v) for v in rgb_resolution_xy)
        self.register_simple_vision_groups([("camera", width, height, 3, "vision", int(rgb_group))])
        depth_width, depth_height = (int(v) for v in depth_resolution_xy)
        self._session.add_unit(
            UnitSpec(
                SENSOR,
                "DepthMap",
                int(depth_group),
                1,
                {
                    "frames": str(frame_change_handling).strip().lower(),
                    "channel_sizes": [(0, (depth_width, depth_height, DEPTH_MAP_LAYERS))],
                },
            )
        )
        return {"Vision": int(rgb_group), "DepthMap": int(depth_group)}

    def register_motor_groups(
        self,
        group_channels: Dict[int, Dict[str, List[str]]],
        *,
        z_neuron_resolution: int,
        positional_servo_default_speed_0_1: Optional[Dict[int, List[float]]] = None,
        positional_servo_incremental_step_0_1: Optional[Dict[int, float]] = None,
    ) -> None:
        """
        Register motors by group: ``{group: {"positional_servo": [names],
        "rotary_motor": [names], "muscle": [names]}}``.
        """
        if z_neuron_resolution <= 0:
            raise ValueError("z_neuron_resolution must be > 0.")
        steps = {int(g): float(v) for g, v in (positional_servo_incremental_step_0_1 or {}).items()}
        for group, step in steps.items():
            if not 0.0 < step <= 1.0:
                raise ValueError(f"positional_servo_incremental_step_0_1[{group}] is {step}. Use a value above 0, at most 1.")
        warn_no_effect(logger, positional_servo_default_speed_0_1=positional_servo_default_speed_0_1 or None)
        for group, channels in sorted(group_channels.items()):
            for unit, name in (("PositionalServo", "positional_servo"), ("RotaryMotor", "rotary_motor")):
                count = len(channels.get(name, []))
                if count:
                    step = steps.get(int(group)) if unit == "PositionalServo" else None
                    self._add_motor(unit, group, count, {"depth": int(z_neuron_resolution)}, step)
            muscles = len(channels.get("muscle", []))
            if muscles:
                self.register_motor_muscle_group(
                    group=group, channel_count=muscles, z_neuron_resolution=z_neuron_resolution
                )

    def register_motor_muscle_group(self, *, group: int, channel_count: int, z_neuron_resolution: int) -> None:
        """
        Register a muscle unit. Each channel gives an excitation from 0 to 1, and
        0 when nothing fired for it.
        """
        if channel_count <= 0:
            raise ValueError("channel_count must be > 0.")
        if z_neuron_resolution <= 0:
            raise ValueError("z_neuron_resolution must be > 0.")
        self._add_motor("Muscle", group, channel_count, {"depth": int(z_neuron_resolution)})

    def register_motor_misc_data(
        self, *, group: int, width: int, height: int, depth: int, number_channels: int = 1
    ) -> None:
        """Register a MiscData motor unit, read with :meth:`read_misc_data`."""
        if int(width) <= 0 or int(height) <= 0 or int(depth) <= 0:
            raise ValueError("MiscData dimensions must be positive integers.")
        if int(number_channels) <= 0:
            raise ValueError("MiscData number_channels must be > 0.")
        size = (int(width), int(height), int(depth))
        self._add_motor("MiscOutput", group, int(number_channels), {"channel_sizes": [(0, size)]})

    def _add_motor(
        self, unit: str, group: int, channels: int, options: Dict[str, Any], step: Optional[float] = None
    ) -> None:
        # As for sensors: registering fewer channels later must not drop the higher ones
        key = (MOTOR, unit, int(group))
        channels = max([int(channels)] + [s.channels for s in self._session.units(MOTOR) if s.key == key])
        self._session.add_unit(UnitSpec(MOTOR, unit, int(group), channels, options, step))

    def register_motor_spatial_pointer(
        self,
        *,
        group: int,
        width: int,
        height: int,
        depth: int,
        encoding: Literal["absolute", "incremental"] = "absolute",
        number_channels: int = 1,
        window_ms: Optional[int] = None,
    ) -> None:
        """
        Register a SpatialPointer unit (x, y, z). Say where it is with
        :meth:`report_pointer_positions`; after that
        ``read_decoded_motor_values("spatial_pointer")`` gives the positions to
        move to, 0 to 1, once the brain commands them. Keys are
        ``(group, axis, "absolute")`` with ``axis`` 0, 1, 2 (plus 3 per channel).
        """
        self._add_pointer("SpatialPointer", group, (width, height, depth), encoding, number_channels, window_ms)

    def register_motor_angular_pointer(
        self,
        *,
        group: int,
        width: int,
        height: int,
        depth: int,
        encoding: Literal["absolute", "incremental"] = "absolute",
        number_channels: int = 1,
        window_ms: Optional[int] = None,
    ) -> None:
        """As :meth:`register_motor_spatial_pointer`, for angles: -1 to 1."""
        self._add_pointer("AngularPointer", group, (width, height, depth), encoding, number_channels, window_ms)

    def _add_pointer(
        self, unit: str, group: int, size: tuple, encoding: str, channels: int, window_ms: Optional[int]
    ) -> None:
        if any(int(v) <= 0 for v in size) or int(channels) <= 0:
            raise ValueError("width, height, depth or number_channels is 0 or less. Set all four above 0.")
        frames = str(encoding).strip().lower()
        if frames not in ("absolute", "incremental"):
            raise ValueError("encoding must be 'absolute' or 'incremental'.")
        warn_no_effect(logger, window_ms=window_ms)
        if frames == "incremental":
            logger.warning("An incremental pointer now gives a target position, not a step. Update how your program uses it.")
        options = {"frames": frames, "channel_sizes": [(0, tuple(int(v) for v in size))]}
        self._add_motor(unit, group, int(channels), options)

    def report_pointer_positions(self, unit: str, positions: Dict[Tuple[int, int], float]) -> None:
        """
        Say where pointers are now, keyed ``(group, axis)``, for
        ``"spatial_pointer"`` or ``"angular_pointer"``. Call it in the main loop.
        An axis gives nothing before its position is known.
        """
        for (group, axis), value in positions.items():
            key = self._pointer_key(unit, group)
            self._session.report_pointer_position(key, int(axis) // 3, int(axis) % 3, float(value))

    def set_pointer_start_positions(self, unit: str, positions: Dict[Tuple[int, int], float]) -> None:
        """
        Say where pointers are after they were moved by hand or reset, keyed
        ``(group, axis)``, for ``"spatial_pointer"`` or ``"angular_pointer"``,
        after :meth:`connect`. Without it a pointer jumps back to where it was.
        As :meth:`set_servo_start_positions`: a wrong position makes it jump.
        """
        for (group, axis), value in positions.items():
            key = self._pointer_key(unit, group)
            self._session.set_pointer_start_position(key, int(axis) // 3, int(axis) % 3, float(value))

    def set_top_speeds(self, unit: str, speeds: Dict[Tuple[int, int], "TopSpeed"]) -> None:
        """
        Who limits how fast joints or pointer axes move, keyed ``(group, channel)``
        (pointers: ``(group, axis)``), after :meth:`connect`. None: FEAGI moves
        them cautiously. A number: the real top speed, as a part of the range per
        second. ``SPEED_BY_CONTROLLER`` (``feagi.pns.outputs.motor``): the
        program limits the speed, stops the hardware when FEAGI is lost and
        reports the positions.

        Set this before the start positions: a new limit makes FEAGI forget where
        a joint is. A start position given earlier is given again only while
        nothing has come from FEAGI and no position was reported since.
        """
        for (group, index), speed in speeds.items():
            if unit == "positional_servo":
                self._session.set_top_speed((MOTOR, "PositionalServo", int(group)), int(index), speed)
            else:
                key = self._pointer_key(unit, group)
                self._session.set_pointer_top_speed(key, int(index) // 3, int(index) % 3, speed)

    @staticmethod
    def _pointer_key(unit: str, group: int) -> Tuple[str, str, int]:
        kinds = {"spatial_pointer": "SpatialPointer", "angular_pointer": "AngularPointer"}
        if unit not in kinds:
            raise ValueError(f"unit is '{unit}', which isn't allowed. Use 'spatial_pointer' or 'angular_pointer'.")
        return (MOTOR, kinds[unit], int(group))

    def register_output(self, output_instance: "BaseOutput") -> None:
        """Register an output (called by the output classes)."""
        from feagi.pns.outputs.motor import RotaryMotor, ServoMotor

        if isinstance(output_instance, ServoMotor):
            unit = "PositionalServo"
            # A gain on the position jumps and passes the top speed FEAGI keeps
            if output_instance.gain != 1.0:
                raise NotImplementedError("FEAGI doesn't support a servo gain yet. Set gain to 1.0.")
        elif isinstance(output_instance, RotaryMotor):
            unit = "RotaryMotor"
            if output_instance.encoding == "incremental":
                raise not_supported("incremental rotary motors")
        else:
            raise not_supported(type(output_instance).__name__)

        group = int(output_instance.preferred_group_id or 0)
        channel = output_instance.preferred_channel_index
        if channel is None:
            channel = self._next_channel.get((unit, group), 0)
        channel = int(channel)
        channels = max(self._next_channel.get((unit, group), 0), channel + 1)

        options: Dict[str, Any] = {}
        if unit == "PositionalServo":
            options["depth"] = output_instance.z_neuron_resolution
            if output_instance.incremental_z_neuron_resolution != output_instance.z_neuron_resolution:
                warn_no_effect(
                    logger, incremental_z_neuron_resolution=output_instance.incremental_z_neuron_resolution
                )
            for other in self._outputs:
                if (
                    isinstance(other, ServoMotor)
                    and other.group_id == group
                    and other.z_neuron_resolution != output_instance.z_neuron_resolution
                ):
                    raise RuntimeError(
                        f"PositionalServo outputs in device group {group} use different z-neuron "
                        "resolutions; use one resolution per motor group."
                    )
        step = next((s.step for s in self._session.units(MOTOR) if s.key == (MOTOR, unit, group)), None)
        # First: a refused motor must leave nothing behind
        self._add_motor(unit, group, channels, options, step)
        self._next_channel[(unit, group)] = channels
        output_instance._register_with_cache(None, group, channel)
        output_instance._mark_registered(group)
        if unit == "PositionalServo":
            self._session.declare_top_speed((MOTOR, unit, group), channel, output_instance.top_speed)
        self._outputs.append(output_instance)

    def _output_at(self, unit: str, group: int, channel: int) -> Any:
        from feagi.pns.outputs.motor import RotaryMotor, ServoMotor

        kind = {"positional_servo": ServoMotor, "rotary_motor": RotaryMotor}.get(unit)
        for output in self._outputs:
            if kind and isinstance(output, kind) and output.group_id == group and output.channel == channel:
                return output
        return None

    # -- sound, pictures and poses --------------------------------------------

    @staticmethod
    def _audio_properties(
        sample_rate_hz: int, window_size: int, hop_size: int, phase_steps: int, floor_db: int, ceiling_db: int
    ) -> Any:
        import feagi_python_ffi as frpl

        return frpl.connector_core.data_types.AudioSpectrumProperties.new_linear(
            int(sample_rate_hz), int(window_size), int(hop_size), int(phase_steps), int(floor_db), int(ceiling_db)
        )

    def write_sensor_audio_spectrum(self, *, group: int, channel_index: int, frame: Any) -> None:
        """Write one ``AudioSpectrumFrame`` of an ``AudioInput`` unit."""
        spectrum = list(zip(frame.get_magnitudes(), frame.get_phase_steps()))
        self._session.set_spectrum((SENSOR, "AudioInput", int(group)), 0, int(channel_index), spectrum)

    def register_motor_audio_output(
        self,
        *,
        group: int,
        number_channels: int = 1,
        sample_rate_hz: int = 16000,
        window_size: int = 1024,
        hop_size: int = 512,
        phase_steps: int = 16,
        magnitude_floor_db: int = -80,
        magnitude_ceiling_db: int = 0,
    ) -> None:
        """Register an AudioOutput unit, read with :meth:`read_motor_audio_spectrum`."""
        if int(number_channels) <= 0:
            raise ValueError("AudioOutput number_channels must be > 0.")
        properties = self._audio_properties(
            sample_rate_hz, window_size, hop_size, phase_steps, magnitude_floor_db, magnitude_ceiling_db
        )
        size = (properties.bin_count, properties.phase_steps, 1)
        self._add_motor("AudioOutput", group, int(number_channels), {"channel_sizes": [(0, size)]})
        self._audio_outputs[int(group)] = properties

    def read_motor_audio_spectrum(self, *, group: int, channel_index: int) -> Any:
        """
        The ``AudioSpectrumFrame`` of the last burst. Silent when the brain makes
        no sound, during a pause and without a connection.
        """
        import feagi_python_ffi as frpl

        spec, channel = self._channel("AudioOutput", "AudioOutput", group, channel_index)
        frame = frpl.connector_core.data_types.AudioSpectrumFrame(self._audio_outputs[spec.group])
        columns = spec.options["channel_sizes"][0][1][0]
        spectrum = self._session.motor_spectrum(spec.key) or []
        for column, (magnitude, phase_step) in enumerate(spectrum[channel * columns : (channel + 1) * columns]):
            if magnitude > 0.0:
                frame.set_column(column, magnitude, phase_step)
        return frame

    def register_motor_simple_vision_output(
        self, *, group: int, width: int, height: int, number_channels: int = 1
    ) -> None:
        """Register a colour picture the brain makes, read with :meth:`read_motor_simple_vision_output`."""
        if int(width) <= 0 or int(height) <= 0:
            raise ValueError("SimpleVisionOutput dimensions must be positive integers.")
        if int(number_channels) <= 0:
            raise ValueError("SimpleVisionOutput number_channels must be > 0.")
        size = (int(width), int(height), 3)
        self._add_motor("SimpleVisionOutput", group, int(number_channels), {"channel_sizes": [(0, size)]})

    def read_motor_simple_vision_output(self, *, group: int, channel_index: int) -> Any:
        """
        The ``ImageFrame`` the brain gave last, or ``None`` if it gave none yet
        or there is no connection.
        """
        spec, channel = self._channel("SimpleVisionOutput", "SimpleVisionOutput", group, channel_index)
        picture = self._session.motor_picture(spec.key)
        if picture is None:
            return None
        import feagi_python_ffi as frpl
        import numpy as np

        width, height, colours = spec.options["channel_sizes"][0][1]
        length = width * height * colours
        pixels = np.frombuffer(picture[channel * length : (channel + 1) * length], np.uint8)
        # All black and never changed: the brain has given this channel no picture
        self._forget_old_pictures()
        if pixels.any():
            # Seen here even when the burst that brought it was not the last one received
            self._pictured.add((spec.group, channel))
        elif (spec.group, channel) not in self._pictured:
            return None
        data_types = frpl.connector_core.data_types
        return data_types.ImageFrame.new_from_array(
            pixels.reshape(height, width, colours).copy(),
            data_types.descriptors.ColorSpace.Gamma,
            data_types.descriptors.MemoryOrderLayout.HeightsWidthsChannels,
        )

    def register_motor_pose_estimation(
        self,
        *,
        group: int,
        width: int,
        height: int,
        depth: int,
        pose_schema: str = "HumanBody",
        number_channels: int = 1,
    ) -> None:
        """
        Register a PoseEstimation unit: ``depth`` joints on a plane of ``width``
        by ``height``, read with :meth:`read_motor_pose_estimation`.
        """
        if int(width) <= 0 or int(height) <= 0 or int(depth) <= 0:
            raise ValueError("PoseEstimation dimensions must be positive integers.")
        if int(number_channels) <= 0:
            raise ValueError("PoseEstimation number_channels must be > 0.")
        warn_no_effect(logger, pose_schema=None if pose_schema == "HumanBody" else pose_schema)
        size = (int(width), int(height), int(depth))
        self._add_motor("PoseEstimation", group, int(number_channels), {"channel_sizes": [(0, size)]})

    def read_motor_pose_estimation(self, *, group: int, channel_index: int) -> Any:
        """
        A ``PoseEstimationData``. A joint that is ``None`` must not be moved; all
        are ``None`` until the brain commands one, during a pause, without a
        connection and without :meth:`allow_motion`. No speed limit holds the
        joints back.
        """
        import feagi_python_ffi as frpl

        spec, channel = self._channel("PoseEstimation", "PoseEstimation", group, channel_index)
        data_types = frpl.connector_core.data_types
        pose = data_types.PoseEstimationData(
            data_types.PoseEstimationProperties(*spec.options["channel_sizes"][0][1])
        )
        for index, joint in enumerate(self._session.read_pose(spec.key, channel) or []):
            if joint is not None:
                pose.set_joint(index, joint)
        return pose

    def _channel(self, unit: str, name: str, group: int, channel: int) -> Tuple[UnitSpec, int]:
        try:
            spec = self._spec(unit, group)
        except ValueError:
            spec = None
        if spec is None or not 0 <= int(channel) < spec.channels:
            raise ValueError(f"{name} group {group} channel {channel} is not registered.")
        return spec, int(channel)

    def _forget_old_pictures(self) -> None:
        """A new registration has black pictures that the brain did not make."""
        if self._pictured_of != self._session.registration:
            self._pictured_of = self._session.registration
            self._pictured.clear()

    def _receive_pictures(self, spec: UnitSpec, new: bool) -> None:
        self._forget_old_pictures()
        changed = (self._session.changed_channels(spec.key) if new else None) or []
        self._pictured.update((spec.group, channel) for channel, fired in enumerate(changed) if fired)

    # -- receiving -----------------------------------------------------------

    def take_death(self) -> bool:
        """True once after the brain's Death area started firing; held firing counts once."""
        return self._session.take_death()

    def receive(self) -> None:
        """
        Take in what the brain sent since the last call. Call it in the main loop.
        Without :meth:`allow_motion`, or with FEAGI lost, motors that can move
        something give nothing and rotary motor and muscle values read 0.
        """
        if not self._connected:
            raise RuntimeError("Not connected to FEAGI. Call brain_output.connect() first.")
        motors = self._session.units(MOTOR)
        if not motors:
            return
        if not self._session.take_loss():
            self._tell_positions()
            self._session.pump()
            self._session.take_loss()
        new = self._session.burst_count != self._seen_burst
        self._seen_burst = self._session.burst_count
        self._notify("on_receive_start", {"output_count": len(motors)})
        self._decoded = {}
        self._misc_frame = {}
        for spec in motors:
            if spec.unit == "PositionalServo":
                self._receive_servo(spec, new)
            elif spec.unit in _POINTERS:
                self._receive_pointer(spec, new)
            elif spec.unit == "SimpleVisionOutput":
                self._receive_pictures(spec, new)
            elif spec.unit in ("AudioOutput", "PoseEstimation"):
                continue  # Read when the program asks
            else:
                self._receive_values(spec, new)
        self._notify("on_receive_complete", {"motor_data": dict(self._decoded)})

    def _tell_positions(self) -> None:
        if self._position_source is None or not self._session.is_connected:
            return
        source, units = self._position_source
        for (group, channel), value in source().items():
            if value is None:  # No reading
                continue
            position = self._position_0_1(group, channel, value, units)
            if not math.isfinite(position):
                continue
            if -0.05 <= position <= 1.05:  # A sensor reads a little past the end
                position = max(0.0, min(1.0, position))
            key = (MOTOR, "PositionalServo", int(group))
            try:
                self._session.report_position(key, int(channel), position)
            except ValueError as refusal:
                if 0.0 <= position <= 1.0:
                    raise
                # One bad reading must not keep the motors from being updated
                if (group, channel) not in self._refused_positions:
                    self._refused_positions.add((group, channel))
                    logger.warning("%s", refusal)

    def _receive_servo(self, spec: UnitSpec, new: bool) -> None:
        from feagi.pns.outputs.motor import ABSOLUTE_TARGET_INCREMENTAL_SPEED

        changed = (self._session.changed_channels(spec.key) if new else None) or []
        for channel in range(spec.channels):
            # Taken also when the read gives nothing: an earlier command ended then
            fired_since = self._session.take_fired(spec.key, channel)
            position = self._session.read_servo(spec.key, channel)
            key = (spec.group, channel)
            if position is None:
                self._servo_given.pop(key, None)
                self._servo_speeds.pop(key, None)
                output = self._output_at("positional_servo", spec.group, channel)
                if output is not None:
                    output._commanded = False
                continue
            speed = self._session.read_servo_speed(spec.key, channel)
            # Full speed until the brain has said one
            self._servo_speeds[key] = speed = 1.0 if speed is None else speed
            output = self._output_at("positional_servo", spec.group, channel)
            if output is not None and (
                output.control_semantics == ABSOLUTE_TARGET_INCREMENTAL_SPEED
                or self._session.speed_by_controller(spec.key, channel)
            ):
                output._current_speed_0_1 = speed
            # With the speed set by the controller a position report can change the value,
            # so only a channel that fired is a command. Else the value glides to its target
            # and every change is handed on
            if self._session.speed_by_controller(spec.key, channel):
                if not fired_since:
                    continue
            elif not (channel < len(changed) and changed[channel]) and self._servo_given.get(key) == position:
                continue
            self._servo_given[key] = position
            self._decoded[("positional_servo", spec.group, channel, "absolute")] = position
            output = self._output_at("positional_servo", spec.group, channel)
            if output is not None:
                output._on_motor_command(_Percentage(position), "absolute")

    def _receive_pointer(self, spec: UnitSpec, new: bool) -> None:
        name = _POINTERS[spec.unit]
        changed = (self._session.changed_channels(spec.key) if new else None) or []
        for channel in range(spec.channels):
            fired = channel < len(changed) and changed[channel]
            for axis in range(3):
                index = channel * 3 + axis
                fired_since = self._session.take_fired(spec.key, index)
                position = self._session.read_pointer(spec.key, channel, axis)
                key = (name, spec.group, index)
                if position is None:
                    self._pointer_given.pop(key, None)
                    continue
                # As for servos in _receive_servo
                if self._session.speed_by_controller(spec.key, channel, axis):
                    if not fired_since:
                        continue
                elif not fired and self._pointer_given.get(key) == position:
                    continue
                self._pointer_given[key] = position
                self._decoded[(name, spec.group, index, "absolute")] = position

    def _receive_values(self, spec: UnitSpec, new: bool) -> None:
        name = _MOTOR_NAMES[spec.unit]
        values = self._session.motor_values(spec.key)
        held = (name, spec.group)
        if values is None:
            # The library gives nothing: keep no earlier speed or activation
            if held in self._held:
                del self._held[held]
                for channel in range(spec.channels):
                    had = self._handed.pop((name, spec.group, channel), None)
                    # A program that keeps the last value has to see a 0
                    if had is not None and name in ("rotary_motor", "muscle"):
                        self._decoded[(name, spec.group, channel, "absolute")] = 0.0
                    output = self._output_at(name, spec.group, channel)
                    if output is not None:
                        self._stop_rotary(output)
            for key in [key for key in self._handed_volumes if key[0] == spec.group and name == "misc_data"]:
                del self._handed_volumes[key]
            return
        self._held[held] = values
        changed = self._session.changed_channels(spec.key) if new else None
        for channel in range(spec.channels):
            fired = changed is not None and changed[channel]
            if name == "misc_data":
                volume = self._volume(spec, values, channel)
                last = self._handed_volumes.get((spec.group, channel))
                if fired or (last is None and volume.any()) or (last is not None and (volume != last).any()):
                    self._handed_volumes[(spec.group, channel)] = volume.copy()
                    self._misc_frame[(spec.group, channel)] = volume
                continue
            value = float(values[channel])
            # A value that changed in a burst that only send() took in is handed on too
            if not fired and self._handed.get((name, spec.group, channel), 0.0) == value:
                continue
            # A 0 that did not come from a burst is the library's reset, not a command
            # It may also be the brain's stop from an earlier burst, so it is still handed on as 0
            self._handed[(name, spec.group, channel)] = value
            self._decoded[(name, spec.group, channel, "absolute")] = value
            output = self._output_at(name, spec.group, channel)
            if output is None:
                continue
            if not fired and value == 0.0:
                self._stop_rotary(output)
            else:
                output._on_motor_command(value, "absolute")

    @property
    def motor_frame_received(self) -> bool:
        """Whether the last :meth:`receive` took in anything for a motor."""
        return bool(self._decoded or self._misc_frame)

    def drain_motor_frames(self, max_frames: int = 1000, on_frame: Optional[Callable] = None) -> int:
        """
        Like :meth:`receive`; the agent already combines the bursts that were not
        read. Returns 1 when a burst came since the last call, else 0.
        """
        if on_frame is not None:
            raise not_supported("raw motor data")
        before = self._seen_burst
        self.receive()
        return int(self._seen_burst != before)

    # -- reading ---------------------------------------------------------------

    def read_decoded_motor_values(
        self, unit: str, group: Optional[int] = None
    ) -> Dict[Tuple[int, int, str], float]:
        """
        What the last :meth:`receive` took in for one unit type
        (``positional_servo``, ``rotary_motor``, ``muscle``), keyed
        ``(group, channel, mode)``. A servo value is the position to move to,
        0 to 1, at the speed FEAGI allows. The speed the brain asks of a servo is
        read with ``read_positional_servo_target_speed_snapshot``.
        """
        values = {
            (g, ch, mode): value
            for (u, g, ch, mode), value in self._decoded.items()
            if u == unit and (group is None or g == int(group))
        }
        if unit != "positional_servo":
            return values
        servos = _ServoValues(values)
        servos.speeds = dict(self._servo_speeds)
        return servos

    def newest_frame_motor_keys(self, unit: str, group: Optional[int] = None) -> set:
        """The keys of :meth:`read_decoded_motor_values`."""
        return set(self.read_decoded_motor_values(unit, group))

    def _spec(self, unit: str, group: int) -> UnitSpec:
        return self._session.unit((MOTOR, unit, int(group)))

    def read_muscle_excitations(self, group: int) -> Dict[int, float]:
        """The excitation of every channel of a muscle unit."""
        spec = self._spec("Muscle", group)
        values = self._held.get(("muscle", spec.group))
        return {ch: 0.0 if values is None else float(values[ch]) for ch in range(spec.channels)}

    def read_rotary_motor_targets(self, group: int, *, mode: str = "held") -> Dict[int, float]:
        """
        The signed speed of every channel of a rotary motor unit. ``held``: the
        last value. ``tick``: 0 for channels the last :meth:`receive` did not get.
        """
        if mode not in ("held", "tick"):
            raise ValueError(f"mode must be 'held' or 'tick', got {mode!r}.")
        spec = self._spec("RotaryMotor", group)
        if mode == "tick":
            got = self.read_decoded_motor_values("rotary_motor", spec.group)
            return {ch: got.get((spec.group, ch, "absolute"), 0.0) for ch in range(spec.channels)}
        values = self._held.get(("rotary_motor", spec.group))
        return {ch: 0.0 if values is None else float(values[ch]) for ch in range(spec.channels)}

    def read_positional_servo_targets(self, group: int) -> Dict[int, float]:
        """
        The position each servo of a group has to move to. A channel that has
        none yet (no position given, motion not allowed) is left out.
        """
        spec = self._spec("PositionalServo", group)
        return {
            ch: self._servo_given[(spec.group, ch)]
            for ch in range(spec.channels)
            if (spec.group, ch) in self._servo_given
        }

    def _volume(self, spec: UnitSpec, values: Any, channel: int) -> Any:
        size = spec.options["channel_sizes"][0][1]
        count = size[0] * size[1] * size[2]
        return values[channel * count : (channel + 1) * count].reshape(size).copy()

    def _misc_spec(self, group: int, channel: int) -> UnitSpec:
        try:
            spec = self._spec("MiscOutput", group)
        except ValueError:
            spec = None
        if spec is None or not 0 <= int(channel) < spec.channels:
            raise ValueError(f"MiscData group {group} channel {channel} is not registered.")
        return spec

    def read_misc_data(self, group: int, channel: int = 0) -> Any:
        """The last MiscData volume, shaped ``(width, height, depth)``."""
        import numpy as np

        spec = self._misc_spec(group, channel)
        values = self._held.get(("misc_data", spec.group))
        if values is None:
            return np.zeros(spec.options["channel_sizes"][0][1], dtype=np.float32)
        return self._volume(spec, values, int(channel))

    def read_misc_data_this_frame(self, group: int, channel: int = 0) -> Any:
        """The volume if the last :meth:`receive` got one for the channel, else zeros."""
        import numpy as np

        spec = self._misc_spec(group, channel)
        volume = self._misc_frame.get((spec.group, int(channel)))
        if volume is not None:
            return volume.copy()
        return np.zeros(spec.options["channel_sizes"][0][1], dtype=np.float32)

    # -- vision ------------------------------------------------------------------

    @property
    def _vision(self) -> Any:
        if self._vision_processor is None:
            from feagi.pns.vision_bridge import VisionProcessor

            self._vision_processor = VisionProcessor(self._session)
        return self._vision_processor

    def register_vision_groups(
        self,
        vision_units: list,
        peripheral_resolution: Optional[Tuple[int, int]] = None,
    ) -> List[int]:
        """
        Register segmented vision, one unit per camera tuple
        ``(modality, width, height, channels, unit, group)``: a 128x128 colour
        centre and eight grey surroundings (32x32 unless given).
        """
        if not vision_units:
            return []
        from feagi.pns import vision_bridge

        width, height = (32, 32) if peripheral_resolution is None else (int(v) for v in peripheral_resolution)
        if width <= 0 or height <= 0:
            raise ValueError("peripheral_resolution values must be positive integers.")
        sizes = [(area, (128, 128, 3) if area == 4 else (width, height, 1)) for area in range(9)]
        groups = []
        for _, input_width, input_height, _, _, group in vision_units:
            spec = UnitSpec(SENSOR, "SegmentedVision", int(group), 1, {"channel_sizes": sizes})
            self._session.check_add(spec)
            vision_bridge.register_segmented(
                self._vision.cache, int(group), (int(input_width), int(input_height)), (width, height)
            )
            self._session.add_unit(spec)
            self._vision_modes[int(group)] = "segmented"
            self._vision_sizes[int(group)] = (int(input_width), int(input_height))
            groups.append(int(group))
        return groups

    def register_simple_vision_groups(self, vision_units: list, channels: int = 1) -> List[int]:
        """Register one colour picture per camera tuple, at the tuple's width and height."""
        if not vision_units:
            return []
        if channels != 1:
            raise not_supported("more than one camera in one vision group")
        from feagi.pns import vision_bridge

        groups = []
        for _, width, height, _, _, group in vision_units:
            size = [(0, (int(width), int(height), 3))]
            spec = UnitSpec(SENSOR, "SimpleVision", int(group), 1, {"channel_sizes": size})
            self._session.check_add(spec)
            vision_bridge.register_simple(self._vision.cache, int(group), (int(width), int(height)))
            self._session.add_unit(spec)
            self._vision_modes[int(group)] = "simple"
            self._vision_sizes[int(group)] = (int(width), int(height))
            groups.append(int(group))
        return groups

    def drop_cached_vision_units(self) -> None:
        """Forget every vision group, before registering cameras anew."""
        self._session.remove_units(lambda spec: spec.unit in ("SimpleVision", "SegmentedVision"))
        self._vision_modes.clear()
        self._vision_sizes.clear()
        self._vision_processor = None

    def write_sensor_vision_frame(self, *, group: int, channel_index: int, frame_rgb: Any) -> None:
        """Write one RGB frame ``(H, W, 3)`` for a registered vision group."""
        mode = self._vision_modes.get(int(group))
        if mode is None:
            raise RuntimeError(
                f"Vision group {int(group)} has not been registered via "
                "register_vision_groups or register_simple_vision_groups."
            )
        import numpy as np

        frame = np.asarray(frame_rgb, dtype=np.uint8)
        if frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError(f"Vision frame must be an RGB ndarray with shape (H, W, 3), got {frame.shape}")
        width, height = self._vision_sizes[int(group)]
        if frame.shape[:2] != (height, width):
            raise ValueError(
                f"The picture is {frame.shape[1]} x {frame.shape[0]} pixels, "
                f"but camera group {int(group)} takes {width} x {height}. "
                f"Resize the picture to {width} x {height}."
            )
        from feagi.pns import vision_bridge

        vision_bridge.write(self._vision, mode, int(group), int(channel_index), frame)

    # -- sensor values -----------------------------------------------------------

    def _write(self, unit: str, group: int, channel: int, values: Any, area: int = 0) -> None:
        self._session.set_sensor((SENSOR, unit, int(group)), area, int(channel), values)

    def write_sensor_depth_map(self, *, group: int, channel_index: int, depth_map_xy: Any) -> None:
        """
        Write one depth map, ``(H, W)`` or ``(H, W, 1)``, values from 0 to 1.
        The depth of a pixel lands at the same place in the brain as its color.
        """
        depth = self._depth_plane(depth_map_xy)
        for spec in self._session.units(SENSOR):
            if spec.unit == "DepthMap" and spec.group == int(group):
                width, height = spec.options["channel_sizes"][0][1][:2]
                if depth.shape[:2] != (height, width):
                    raise ValueError(
                        f"The depth map is {depth.shape[1]} x {depth.shape[0]} pixels, "
                        f"but depth group {int(group)} takes {width} x {height}."
                    )
        # The core reads a grid X slowest, then Y. As in a picture, x is the
        # column and y counts from the bottom row.
        self._write("DepthMap", group, channel_index, depth[::-1, :, 0].T.ravel().tolist())

    @staticmethod
    def _depth_plane(depth_map_xy: Any) -> Any:
        """Check a depth plane and give it as ``(H, W, 1)`` float32."""
        import numpy as np

        depth = np.asarray(depth_map_xy, dtype=np.float32)
        if depth.ndim == 2:
            depth = depth[:, :, None]
        if depth.ndim != 3 or depth.shape[2] != DEPTH_MAP_LAYERS:
            raise ValueError(f"Depth map must be (H, W) or (H, W, 1); depth rides on potential, got {depth.shape}")
        if np.any(depth < 0.0) or np.any(depth > 1.0):
            raise ValueError("Depth map values must be in [0, 1].")
        return depth

    @staticmethod
    def rgb_frame_to_depth_map_levels(frame_rgb: Any, depth_levels: int) -> Any:
        """
        A one-layer depth plane from the brightness of an RGB frame, in steps of
        ``1 / depth_levels``. Returns ``(H, W, 1)`` float32.
        """
        if int(depth_levels) <= 0:
            raise ValueError("depth_levels must be > 0.")
        import numpy as np

        frame = np.asarray(frame_rgb, dtype=np.uint8)
        if frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError("frame_rgb must be an RGB ndarray with shape (H, W, 3).")
        luminance = (
            0.299 * frame[:, :, 0].astype(np.float32)
            + 0.587 * frame[:, :, 1].astype(np.float32)
            + 0.114 * frame[:, :, 2].astype(np.float32)
        ) / 255.0
        levels = int(depth_levels)
        level = np.clip(np.round(luminance * (levels - 1)), 0, levels - 1) + 1.0
        return (level / float(levels)).astype(np.float32)[:, :, None]

    def write_rgbd_tick(
        self,
        *,
        rgb_group: int,
        depth_group: int,
        channel_index: int,
        frame_rgb: Any,
        depth_map_xy: Any = None,
        depth_levels: Optional[int] = None,
    ) -> None:
        """Write RGB and depth together. Without ``depth_map_xy`` it comes from the frame's brightness."""
        self.write_sensor_vision_frame(group=rgb_group, channel_index=channel_index, frame_rgb=frame_rgb)
        if depth_map_xy is None:
            if depth_levels is None:
                raise ValueError("depth_levels must be provided when depth_map_xy is None.")
            depth_map_xy = self.rgb_frame_to_depth_map_levels(frame_rgb, int(depth_levels))
        self.write_sensor_depth_map(group=depth_group, channel_index=channel_index, depth_map_xy=depth_map_xy)

    def write_sensor_scalar(self, *, unit_key: str, group: int, channel_index: int, scalar_0_1: float) -> None:
        """One value from 0 to 1 (``Proximity``, ``Servo``, ``Shock``, ``MiscData``)."""
        if unit_key not in ("Proximity", "Servo", "Shock", "MiscData"):
            raise ValueError(
                f"Unsupported sensor write unit '{unit_key}'. "
                "Supported units: ['Proximity', 'Servo', 'Shock', 'MiscData']"
            )
        value = float(scalar_0_1)
        if math.isnan(value):  # No reading. min() would make it the maximum
            return
        value = max(0.0, min(1.0, value))
        self._write(_SENSOR_UNITS[unit_key], group, channel_index, [value])

    def write_sensor_signed_scalar(
        self, *, unit_key: str, group: int, channel_index: int, scalar_neg1_1: float
    ) -> None:
        """One value from -1 to 1 (``Force``). Out of range raises ``ValueError``."""
        value = self._signed([scalar_neg1_1], "scalar_neg1_1")
        if unit_key != "Force":
            raise ValueError(f"Unsupported signed sensor write unit '{unit_key}'. Supported units: ['Force']")
        self._write("Force", group, channel_index, value)

    @staticmethod
    def _signed(values: Any, name: str, count: int = 1) -> List[float]:
        numbers = [float(v) for v in values]
        if len(numbers) != count or not all(-1.0 <= v <= 1.0 for v in numbers):
            raise ValueError(f"{name} must be {count} number(s) within [-1.0, 1.0], got {values!r}.")
        return numbers

    def write_sensor_raw_imu(
        self,
        *,
        group: int,
        channel_index: int,
        accelerometer_xyz: Tuple[float, float, float],
        gyroscope_xyz: Tuple[float, float, float],
        magnetometer_xyz: Tuple[float, float, float],
    ) -> None:
        """Write accelerometer, gyroscope and magnetometer, each axis from -1 to 1."""
        readings = [
            self._signed(accelerometer_xyz, "accelerometer_xyz", 3),
            self._signed(gyroscope_xyz, "gyroscope_xyz", 3),
            self._signed(magnetometer_xyz, "magnetometer_xyz", 3),
        ]
        for area, values in enumerate(readings):
            self._write("RawImu", group, channel_index, values, area)

    def write_sensor_raw_imu_accelerometer(
        self, *, group: int, channel_index: int, accelerometer_xyz: Tuple[float, float, float]
    ) -> None:
        """Write only the accelerometer of a Raw IMU channel."""
        values = self._signed(accelerometer_xyz, "accelerometer_xyz", 3)
        self._write("RawImu", group, channel_index, values, 0)

    def write_sensor_raw_imu_gyroscope(
        self, *, group: int, channel_index: int, gyroscope_xyz: Tuple[float, float, float]
    ) -> None:
        """Write only the gyroscope of a Raw IMU channel."""
        values = self._signed(gyroscope_xyz, "gyroscope_xyz", 3)
        self._write("RawImu", group, channel_index, values, 1)

    def write_sensor_raw_imu_magnetometer(
        self, *, group: int, channel_index: int, magnetometer_xyz: Tuple[float, float, float]
    ) -> None:
        """Write only the magnetometer of a Raw IMU channel."""
        values = self._signed(magnetometer_xyz, "magnetometer_xyz", 3)
        self._write("RawImu", group, channel_index, values, 2)

    def write_sensor_smart_imu(
        self, *, group: int, channel_index: int, quaternion_wxyz: Tuple[float, float, float, float]
    ) -> None:
        """Write an orientation quaternion ``(w, x, y, z)``."""
        values = self._signed(quaternion_wxyz, "quaternion_wxyz", 4)
        self._write("SmartImu", group, channel_index, values)

    def write_sensor_cartesian_position(
        self, *, group: int, channel_index: int, position_xyz_0_1: Tuple[float, float, float]
    ) -> None:
        """Write a position, each axis from 0 to 1 over the caller's workspace."""
        values = [float(v) for v in position_xyz_0_1]
        if len(values) != 3 or not all(0.0 <= v <= 1.0 for v in values):
            raise ValueError(f"position_xyz_0_1 must be 3 numbers within [0.0, 1.0], got {position_xyz_0_1!r}.")
        self._write("CartesianPosition", group, channel_index, values)

    def flush_sensory_bytes(self) -> int:
        """Send the new sensor values. Returns 1 when something went, else 0."""
        if not self._connected:
            raise RuntimeError("FEAGI client is not initialized. Call connect() first.")
        if self._vision_processor is not None:
            self._vision_processor.flush()
        return int(self._session.send() is not None)

    # -- monitors --------------------------------------------------------------

    def attach_monitor(self, monitor: "Monitor") -> None:
        self._monitors.append(monitor)

    def detach_monitor(self, monitor: "Monitor") -> None:
        if monitor in self._monitors:
            self._monitors.remove(monitor)

    def _notify(self, event: str, data: Dict[str, Any]) -> None:
        for monitor in self._monitors:
            try:
                getattr(monitor, event)(data)
            except Exception as error:
                logger.error("Error in monitor %s: %s", monitor.__class__.__name__, error)

    def get_output_count(self) -> int:
        return len(self._outputs)


# Global singleton instance
brain_output = BrainOutput()
