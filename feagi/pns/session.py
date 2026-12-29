"""
The one connection to FEAGI that ``brain_input`` and ``brain_output`` share.

A second agent of the same name replaces the first, so there is only one. The
connection, the reconnect, what a motor gives and when a body may move are the
agent library's. This module keeps the list of sensors and motors, and passes
calls on. It starts no thread: the library is asked whenever the program calls
``send`` or ``receive``.
"""

from __future__ import annotations

import base64
import binascii
import logging
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

from feagi.pns._agent_id import saved_agent_id

logger = logging.getLogger("feagi.pns.session")

#: Where FEAGI listens for agents when nothing else is said.
DEFAULT_FEAGI_PORT: int = 7446

SENSOR = "sensor"
MOTOR = "motor"

#: Motor units with targets -> targets per channel (a pointer has three axes)
_TARGETS = {"PositionalServo": 1, "SpatialPointer": 3, "AngularPointer": 3}

#: (``sensor`` or ``motor``, the core's name of the unit, group)
UnitKey = Tuple[str, str, int]

#: Why a sensor or motor can't be added or removed once the agent has registered.
PARTS_FIXED_MESSAGE = (
    "Sensors and motors can't be added or removed after registration, or once you've used them. "
    "Register again with the changes included: disconnect, make the changes, then connect. "
    "A removed sensor or motor loses its brain area and wiring"
)

#: Kinds the core's agent does not take yet, as users know them.
NOT_SUPPORTED: Dict[str, str] = {
    "DigitalGpio": "digital GPIO",
    "DigitalGpioOutput": "digital GPIO",
    "TextOutput": "text output",
    "MidiInput": "MIDI input",
    "MidiOutput": "MIDI output",
    "Gaze": "gaze control",
    "ImageEnhancements": "image enhancements",
}


def not_supported(kind: str) -> NotImplementedError:
    return NotImplementedError(f"FEAGI doesn't support {kind} yet. Remove it from your program.")


def warn_no_effect(log: logging.Logger, **arguments: Any) -> None:
    """Old arguments are still taken, so that a program starts. Each one given is named."""
    for name, value in arguments.items():
        if value is not None:
            log.warning("`%s` no longer does anything. You can remove it.", name)


def agent_name_of(agent_descriptor_b64: Optional[str]) -> str:
    """
    The name in an agent descriptor (48 bytes, the name in bytes 24 to 44), or the
    one in ``FEAGI_AGENT_DESCRIPTOR_B64``. Empty when there is no descriptor.
    """
    value = agent_descriptor_b64 or os.environ.get("FEAGI_AGENT_DESCRIPTOR_B64")
    if not value:
        return ""
    try:
        raw = base64.b64decode(value, validate=True)
    except (ValueError, binascii.Error) as exc:
        raise RuntimeError("agent_id must be a base64 AgentDescriptor (48 bytes).") from exc
    if len(raw) != 48:
        raise RuntimeError("agent_id must decode to 48 bytes (AgentDescriptor).")
    name = raw[24:44].split(b"\0")[0].decode("ascii", "replace").strip()
    # The characters FEAGI takes in no name
    return "".join(c for c in name if c not in "/*$?#")


def _binding() -> Any:
    from feagi_python_ffi import agent

    return agent


@dataclass
class UnitSpec:
    """One sensor or motor the program registered."""

    direction: str
    unit: str
    group: int
    channels: int = 1
    #: Keyword arguments of the binding's ``UnitRequest``.
    options: Dict[str, Any] = field(default_factory=dict)
    #: Of a servo unit: the part of the range that one full command moves.
    step: Optional[float] = None

    @property
    def key(self) -> UnitKey:
        return (self.direction, self.unit, self.group)

    def request(self) -> Any:
        request_class = _binding().UnitRequest
        make = request_class.sensor if self.direction == SENSOR else request_class.motor
        return make(self.unit, group=self.group, channels=self.channels, **self.options)


class Session:
    """
    Thread-safe. ``agent_factory`` builds the binding's ``Agent``; tests pass
    their own.
    """

    def __init__(self, agent_factory: Optional[Callable[..., Any]] = None) -> None:
        self._lock = threading.RLock()
        self._agent_factory = agent_factory
        self._units: Dict[UnitKey, UnitSpec] = {}
        #: (unit key, channel, axis or None) -> top speed or SPEED_BY_CONTROLLER, given again
        #: to each new agent
        self._top_speeds: Dict[Tuple[UnitKey, int, Optional[int]], Any] = {}
        #: As above -> (start position, bursts and registration when it was given)
        self._starts: Dict[Tuple[UnitKey, int, Optional[int]], Tuple[float, int, int]] = {}
        self._places: Dict[UnitKey, int] = {}
        #: The time of ``stop_without_brain``, given again to each new agent. None: not called
        self._stop_after: Optional[float] = None
        #: (unit key, servo channel or pointer channel * 3 + axis) that fired in a burst
        #: and that no ``receive`` has taken yet
        self._fired: set = set()
        self._agent: Any = None
        #: ``next_event`` gave "connected" for this agent: until then it lets no motion be allowed
        self._told_connected = False
        self.agent_uuid: Optional[str] = None
        #: Temporary (``_agent_id``): (name, saved ID) when the program passed none
        self._saved_id: Optional[Tuple[str, str]] = None
        self._dirty = False
        self.name = ""
        #: ``name`` is the program's ``agent_name``, which no descriptor replaces
        self._named = False
        self.host: Optional[str] = None
        self.port = DEFAULT_FEAGI_PORT
        #: ``connected``, ``paused``, ``lost`` or ``not_connected``.
        self.link = "not_connected"
        self.lost_reason: Optional[str] = None
        self._loss_waits = False
        self.last_error: Optional[str] = None
        #: Counts the bursts taken in, so each reader can tell whether there is a new one.
        self.burst_count = 0
        #: Changes when what the motors held is gone: a new agent, a loss, a new registration.
        self.registration = 0
        self.is_dead = False
        #: The Death area fired in the last burst; an activation ``take_death`` has not given yet
        self._was_dead = False
        self._death_waits = False
        #: Who uses the connection now: ``brain_input``, ``brain_output``.
        self._users: set = set()

    # -- what the program registered -----------------------------------

    def configure(
        self,
        *,
        host: str,
        port: Optional[int] = None,
        name: Optional[str] = None,
        agent_uuid: Optional[str] = None,
        agent_name: Optional[str] = None,
    ) -> None:
        """``name`` is the descriptor's; ``agent_name`` wins over it."""
        with self._lock:
            if agent_name is not None:
                name, self._named = agent_name, True
            elif self._named:
                name = None
            changed = (
                (host, port or self.port) != (self.host, self.port)
                or (name is not None and name != self.name)
                or (agent_uuid is not None and agent_uuid != self.agent_uuid)
            )
            self.host = host
            if port:
                self.port = int(port)
            if name is not None:
                self.name = name
            if agent_uuid is not None:
                self.agent_uuid = agent_uuid
            if changed and self._agent is not None:
                self._dirty = True

    def add_unit(self, spec: UnitSpec) -> None:
        if spec.unit in NOT_SUPPORTED:
            raise not_supported(NOT_SUPPORTED[spec.unit])
        spec.request()  # Refused now, not at connect
        with self._lock:
            self.check_add(spec)
            self._units[spec.key] = spec

    def check_add(self, spec: UnitSpec) -> None:
        """Raise if ``spec`` would change what the agent registered with."""
        with self._lock:
            if self._agent is not None and self._units.get(spec.key) != spec:
                raise RuntimeError(PARTS_FIXED_MESSAGE)

    def remove_units(self, predicate: Callable[[UnitSpec], bool]) -> None:
        with self._lock:
            keys = [key for key, spec in self._units.items() if predicate(spec)]
            if keys and self._agent is not None:
                raise RuntimeError(PARTS_FIXED_MESSAGE)
            for key in keys:
                del self._units[key]

    def units(self, direction: Optional[str] = None) -> List[UnitSpec]:
        with self._lock:
            return [s for s in self._units.values() if direction in (None, s.direction)]

    def unit(self, key: UnitKey) -> UnitSpec:
        with self._lock:
            spec = self._units.get(key)
            if spec is None:
                raise ValueError(f"{key[1]} group {key[2]} is not registered.")
            return spec

    # -- the agent ------------------------------------------------------

    def agent(self) -> Any:
        """The agent for the units registered now, built anew after a change."""
        with self._lock:
            if self._agent is not None and not self._dirty:
                return self._agent
            if self.host is None:
                raise RuntimeError("configure(...) must be called before FEAGI is used.")
            if not self._units:
                raise RuntimeError("No sensor or motor is registered.")
            agent_uuid = self.agent_uuid
            if agent_uuid is None:
                if self._saved_id is None or self._saved_id[0] != self.name:
                    self._saved_id = (self.name, saved_agent_id(self.name))
                agent_uuid = self._saved_id[1]
            self.disconnect()
            factory = self._agent_factory or _binding().Agent
            specs = list(self._units.values())
            agent = factory(
                self.name,
                self.host,
                self.port,
                [s.request() for s in specs],
                agent_uuid=agent_uuid,
            )
            self._agent = agent
            try:
                self._places = {spec.key: place for place, spec in enumerate(specs)}
                steps = [(place, spec.step) for place, spec in enumerate(specs) if spec.step is not None]
                if steps:
                    agent.describe_steps(steps)
                for (key, channel, axis), speed in self._top_speeds.items():
                    if key in self._places:
                        self._give_top_speed(self._places[key], channel, axis, speed)
                if self._stop_after is not None:
                    agent.stop_without_brain(self._stop_after)
            except BaseException:
                # An agent without all of its limits must never be used
                self._agent, self._places = None, {}
                agent.disconnect()
                raise
            self._dirty = False
            return self._agent

    def place(self, key: UnitKey) -> int:
        with self._lock:
            self.agent()
            self.unit(key)
            return self._places[key]

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._agent is not None and not self._dirty and self._agent.is_connected

    def connect(self, timeout_s: float = 15.0) -> None:
        """Wait until FEAGI took the registration. Raises ``RuntimeError``."""
        deadline = time.monotonic() + timeout_s
        agent = self.agent()
        while not (agent.is_connected and self._told_connected):
            self._take(agent.next_event(0.05))
            if time.monotonic() >= deadline and not (agent.is_connected and self._told_connected):
                raise RuntimeError(
                    self.last_error or f"FEAGI at {self.host}:{self.port} did not answer."
                )

    def pump(self) -> bool:
        """
        Take in what FEAGI sent, without waiting. True when a burst is among it.
        While FEAGI is away, an attempt to connect can take some seconds.
        """
        with self._lock:
            if self._agent is not None and self._dirty and self._units:
                self.agent()
            agent = self._agent
        if agent is None:
            return False
        burst = False
        while True:
            event = agent.next_event(0.0)
            if event.kind == "nothing":
                return burst
            burst = self._take(event) or burst
            # After a loss the next attempt to connect can block: the motors come first
            if event.kind in ("burst", "lost", "not_connected"):
                return burst

    def _take(self, event: Any) -> bool:
        kind = event.kind
        if kind == "nothing":
            return False
        if kind == "burst":
            self.link = "connected"
            # Data again after a silence: the same registration, and no new "connected" comes
            self._told_connected = True
            self.burst_count += 1
            self.is_dead = bool(event.is_dead)
            with self._lock:
                self._death_waits = self._death_waits or (self.is_dead and not self._was_dead)
                self._was_dead = self.is_dead
            self._collect_fired()
            if event.refused:
                logger.warning("[FEAGI] %s", event.too_old or event.refused)
            return True
        if kind in ("connected", "lost"):
            self.registration += 1
            with self._lock:
                self._fired.clear()
                self._forget_death()
        if kind in ("connected", "lost"):
            self._told_connected = kind == "connected"
        if kind == "connected":
            self.link, self.lost_reason, self.last_error = "connected", None, None
            logger.info(
                "[FEAGI] Connected. A body moves only after brain_output.allow_motion()."
            )
        elif kind == "paused":
            self.link = "paused"
        elif kind == "lost":
            self.link, self.lost_reason = "lost", event.lost_reason
            self._loss_waits = True
            logger.warning(
                "[FEAGI] Lost FEAGI (%s). No motor command is given now; the program has to "
                "bring the body to a safe state.",
                event.lost_reason,
            )
        elif kind == "not_connected":
            self.link = "not_connected"
            if event.error != self.last_error:
                logger.warning("[FEAGI] %s", event.error)
            self.last_error = event.error
        return False

    def _collect_fired(self) -> None:
        """What fired in this burst. The agent only tells it until the next burst."""
        with self._lock:
            if self._agent is None:
                return
            for key, place in self._places.items():
                axes = _TARGETS.get(key[1]) if key[0] == MOTOR else None
                if axes is None:
                    continue
                for channel, fired in enumerate(self._agent.changed_channels(place) or []):
                    if fired:
                        self._fired.update((key, channel * axes + axis) for axis in range(axes))

    def take_fired(self, key: UnitKey, index: int) -> bool:
        """Whether a servo channel or pointer axis fired since this was last asked."""
        with self._lock:
            fired = (key, index) in self._fired
            self._fired.discard((key, index))
            return fired

    def take_loss(self) -> bool:
        """
        True once after FEAGI was lost, also when ``send`` took that in. The
        motors have to be stopped before anything that can block.
        """
        with self._lock:
            waits, self._loss_waits = self._loss_waits, False
            return waits

    def take_death(self) -> bool:
        """True once after the Death area started firing, also when ``send`` took that in."""
        with self._lock:
            waits, self._death_waits = self._death_waits, False
            return waits

    def _forget_death(self) -> None:
        self._was_dead = self._death_waits = False

    def join(self, user: str, timeout_s: float = 15.0) -> None:
        """Connect for one of the two sides."""
        self.connect(timeout_s)
        with self._lock:
            self._users.add(user)

    def leave(self, user: str) -> None:
        """The connection closes when neither side uses it any more."""
        with self._lock:
            self._users.discard(user)
            last = not self._users
        if last:
            self.disconnect()

    def disconnect(self) -> None:
        with self._lock:
            agent, self._agent = self._agent, None
            self._told_connected = False
            self._places = {}
            self._fired.clear()
            self._loss_waits = False
            self._forget_death()
            self.registration += 1
            self.link = "not_connected"
        if agent is not None:
            agent.disconnect()

    def reset(self) -> None:
        """Forget every registration (tests and reconfiguration)."""
        self.disconnect()
        with self._lock:
            self._units.clear()
            self._users.clear()
            self._top_speeds.clear()
            self._starts.clear()
            self._stop_after = None
            self._dirty = False
            self.host, self.port, self.name = None, DEFAULT_FEAGI_PORT, ""
            self._named = False
            self.agent_uuid = None
            self._saved_id = None

    # -- sensors ----------------------------------------------------------

    def set_sensor(self, key: UnitKey, area: int, channel: int, values: Any) -> None:
        with self._lock:
            place = self.place(key)
            self._agent.set_sensor(place, area, channel, values)

    def set_picture(self, key: UnitKey, area: int, channel: int, picture: bytes) -> None:
        with self._lock:
            place = self.place(key)
            self._agent.set_sensor_picture(place, area, channel, picture)

    def set_spectrum(self, key: UnitKey, area: int, channel: int, spectrum: List[Tuple[float, int]]) -> None:
        with self._lock:
            place = self.place(key)
            self._agent.set_sensor_spectrum(place, area, channel, spectrum)

    def set_token(self, key: UnitKey, area: int, channel: int, token: int) -> None:
        with self._lock:
            place = self.place(key)
            self._agent.set_sensor_token(place, area, channel, token)

    def shape(self, key: UnitKey, area: int = 0) -> Optional[Dict[str, Any]]:
        with self._lock:
            place = self.place(key)
            return self._agent.shape(place, area)

    # -- motors. What they give, and when, is the library's ---------------

    def _motor_place(self, key: UnitKey) -> Optional[int]:
        """
        Where to read a motor, or None without a registration. The library's reads can still give the last
        burst then, and leave it to its caller to give nothing.
        """
        place = self.place(key)
        return place if self._agent.is_connected else None

    def motor_values(self, key: UnitKey, area: int = 0) -> Any:
        with self._lock:
            place = self._motor_place(key)
            return None if place is None else self._agent.motor_values(place, area)

    def motor_picture(self, key: UnitKey) -> Optional[bytes]:
        with self._lock:
            place = self._motor_place(key)
            return None if place is None else self._agent.motor_picture(place, 0)

    def motor_spectrum(self, key: UnitKey) -> Optional[List[Tuple[float, int]]]:
        with self._lock:
            place = self._motor_place(key)
            return None if place is None else self._agent.motor_spectrum(place, 0)

    def read_pose(self, key: UnitKey, channel: int) -> Optional[List[Optional[Tuple[float, float, float]]]]:
        with self._lock:
            place = self._motor_place(key)
            return None if place is None else self._agent.read_pose(place, channel)

    def changed_channels(self, key: UnitKey) -> Optional[List[bool]]:
        with self._lock:
            place = self._motor_place(key)
            return None if place is None else self._agent.changed_channels(place)

    def read_servo(self, key: UnitKey, channel: int) -> Optional[float]:
        with self._lock:
            place = self._motor_place(key)
            return None if place is None else self._agent.read_servo(place, channel)

    def read_servo_speed(self, key: UnitKey, channel: int) -> Optional[float]:
        with self._lock:
            place = self._motor_place(key)
            return None if place is None else self._agent.read_servo_speed(place, channel)

    def report_position(self, key: UnitKey, channel: int, position: float) -> None:
        with self._lock:
            place = self.place(key)
            self._agent.report_position(place, channel, position)
            self._starts.pop((key, channel, None), None)

    def set_start_position(self, key: UnitKey, channel: int, position: float) -> None:
        with self._lock:
            place = self.place(key)
            self._agent.set_start_position(place, channel, position)
            self._fired.discard((key, channel))
            self._starts[(key, channel, None)] = (position, self.burst_count, self.registration)

    def set_top_speed(self, key: UnitKey, channel: int, per_second: Any) -> None:
        self._keep_top_speed(key, channel, None, per_second)

    def read_pointer(self, key: UnitKey, channel: int, axis: int) -> Optional[float]:
        with self._lock:
            place = self._motor_place(key)
            return None if place is None else self._agent.read_pointer(place, channel, axis)

    def report_pointer_position(self, key: UnitKey, channel: int, axis: int, position: float) -> None:
        with self._lock:
            place = self.place(key)
            self._agent.report_pointer_position(place, channel, axis, position)
            self._starts.pop((key, channel, axis), None)

    def set_pointer_start_position(self, key: UnitKey, channel: int, axis: int, position: float) -> None:
        with self._lock:
            place = self.place(key)
            self._agent.set_pointer_start_position(place, channel, axis, position)
            self._fired.discard((key, channel * 3 + axis))
            self._starts[(key, channel, axis)] = (position, self.burst_count, self.registration)

    def set_pointer_top_speed(self, key: UnitKey, channel: int, axis: int, per_second: Any) -> None:
        self._keep_top_speed(key, channel, axis, per_second)

    def declare_top_speed(self, key: UnitKey, channel: int, speed: Any) -> None:
        """As :meth:`set_top_speed`, also before FEAGI is configured: then the next agent gets it."""
        with self._lock:
            if self._agent is not None and not self._dirty:
                if speed is not None or (key, channel, None) in self._top_speeds:
                    self._keep_top_speed(key, channel, None, speed)
            elif speed is None:
                self._top_speeds.pop((key, channel, None), None)
            else:
                self._top_speeds[(key, channel, None)] = speed

    def speed_by_controller(self, key: UnitKey, channel: int, axis: Optional[int] = None) -> bool:
        from feagi.pns.outputs.motor import SPEED_BY_CONTROLLER

        with self._lock:
            return self._top_speeds.get((key, channel, axis)) is SPEED_BY_CONTROLLER

    def _keep_top_speed(self, key: UnitKey, channel: int, axis: Optional[int], speed: Any) -> None:
        with self._lock:
            place = self.place(key)
            self._give_top_speed(place, channel, axis, speed)
            if speed is None:
                self._top_speeds.pop((key, channel, axis), None)
            else:
                self._top_speeds[(key, channel, axis)] = speed
            self._give_start_again(place, key, channel, axis)

    def _give_start_again(self, place: int, key: UnitKey, channel: int, axis: Optional[int]) -> None:
        """
        A new limit makes the library forget where the joint is. A start position
        is given again only if no command can have come since: no burst, no new
        connection (and no report, which drops it).
        """
        start = self._starts.get((key, channel, axis))
        if start is None or start[1:] != (self.burst_count, self.registration):
            return
        if axis is None:
            self._agent.set_start_position(place, channel, start[0])
        else:
            self._agent.set_pointer_start_position(place, channel, axis, start[0])

    def _give_top_speed(self, place: int, channel: int, axis: Optional[int], speed: Any) -> None:
        from feagi.pns.outputs.motor import SPEED_BY_CONTROLLER

        by_controller = speed is SPEED_BY_CONTROLLER
        if axis is None:
            if by_controller:
                self._agent.set_speed_by_controller(place, channel)
            else:
                self._agent.set_top_speed(place, channel, speed)
        elif by_controller:
            self._agent.set_pointer_speed_by_controller(place, channel, axis)
        else:
            self._agent.set_pointer_top_speed(place, channel, axis, speed)

    def allow_motion(self) -> bool:
        with self._lock:
            return self.agent().allow_motion()

    def may_move(self) -> bool:
        with self._lock:
            agent = self._agent
        return False if agent is None else agent.may_move()

    def stop_without_brain(self, seconds: float) -> None:
        """Given to the agent now, if there is one, and to every new one."""
        with self._lock:
            if self._agent is not None:
                self._agent.stop_without_brain(seconds)  # Refused: not kept
            self._stop_after = seconds

    def is_brain_too_slow(self) -> bool:
        with self._lock:
            agent = self._agent
        return False if agent is None else agent.is_brain_too_slow()

    def send(self) -> Optional[int]:
        """Send the new values. The data frame's number, or None if nothing went."""
        with self._lock:
            # A pump can block while it connects again: not before the motors are stopped
            # Only brain_output.receive() stops them, so without it sending has to go on
            stop_first = self._loss_waits and "output" in self._users and any(key[0] == MOTOR for key in self._units)
        if not stop_first:
            self.pump()
        with self._lock:
            agent = self._agent
        return None if agent is None else agent.send()


#: The connection ``brain_input`` and ``brain_output`` use.
session = Session()
