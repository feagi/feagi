"""
FEAGI Brain Input Manager

The sensors a program registers as input objects (cameras, SmartIMU, infrared),
sent on the connection it shares with ``brain_output``.
"""

from __future__ import annotations

import base64
import binascii
import logging
import time
from dataclasses import replace
from datetime import datetime
from typing import TYPE_CHECKING, Any, Dict, List, Optional

from feagi.pns import session as _session_module
from feagi.pns.session import not_supported, warn_no_effect

if TYPE_CHECKING:
    from feagi.pns.inputs.base import BaseInput
    from feagi.pns.observability.monitor import Monitor

logger = logging.getLogger("feagi.pns.brain_input")


def decode_cortical_id_to_subtype(cortical_area_id: str) -> bytes:
    """
    Decode base64 cortical ID to subtype bytes (bytes 1-3).

    Cortical ID layout: byte 0 = category (i/o), bytes 1-3 = unit identifier.
    e.g. aXN2aQkAAAA= (vision_LL) -> b'svi' (SegmentedVision)

    Args:
        cortical_area_id: Base64-encoded cortical ID string.

    Returns:
        3-byte subtype (e.g. b'svi', b'img', b'mis').
    """
    decoded = base64.b64decode(cortical_area_id)
    if len(decoded) < 4:
        raise ValueError(
            f"Cortical ID must be at least 4 bytes, got {len(decoded)}"
        )
    return bytes(decoded[1:4])


class BrainInput:
    """
    Global brain input manager. Use the module-level ``brain_input``.

    Example:
        from feagi.pns import brain_input
        from feagi.pns.inputs import Camera

        brain_input.configure(feagi_host="localhost", agent_name="webcam")
        camera = Camera.register(resolution=(640, 480))
        brain_input.connect()
        while True:
            camera.set_frame(frame)
            brain_input.send()
    """

    def __init__(self, session: Optional[_session_module.Session] = None) -> None:
        self._given_session = session
        self._inputs: List["BaseInput"] = []
        self._vision_processor: Any = None
        self._monitors: List["Monitor"] = []
        self._next_group_id = 0
        self._host: Optional[str] = None
        self._port: Optional[int] = None
        self._agent_id: Optional[str] = None
        self._agent_uuid: Optional[str] = None
        self._agent_name: Optional[str] = None
        self._timeout_s = 15.0
        self._connected = False

    @property
    def _session(self) -> _session_module.Session:
        return self._given_session or _session_module.session

    @property
    def _cache(self) -> Any:
        """The image processor of the cameras, which ``Camera`` adjusts while it runs."""
        return None if self._vision_processor is None else self._vision_processor.cache

    def configure(
        self,
        *,
        feagi_host: str,
        feagi_port: Optional[int] = None,
        connection_timeout_ms: Optional[int] = None,
        registration_retries: Optional[int] = None,
        motor_port: Optional[int] = None,
        registration_port: Optional[int] = None,
        transport: Optional[str] = None,
        api_port: Optional[int] = None,
        feagi_http_timeout_s: Optional[float] = None,
        heartbeat_interval_s: Optional[float] = None,
        heartbeat_join_timeout_s: Optional[float] = None,
        auth_token_b64: Optional[str] = None,
        agent_uuid: Optional[str] = None,
        agent_name: Optional[str] = None,
    ) -> None:
        """
        Say where FEAGI is.

        Args:
            feagi_host: FEAGI's hostname or IP address.
            feagi_port: FEAGI's port for agents (default 7446).
            connection_timeout_ms: With ``registration_retries``, how long
                :meth:`connect` waits.
            agent_uuid: Leave it out. An ID is made at the first start, saved on this computer
                and reused. Pass one only if another tool already keeps an ID for this program.
            agent_name: This program's name. FEAGI finds the program's cortical areas by it, so
                keep it the same: a new name gets new, empty areas. Use a different name for
                each program on this computer, or they delete each other's areas.

        The other arguments are those of the earlier FEAGI and have no effect.
        """
        if not feagi_host:
            raise ValueError("feagi_host must be provided (no defaults in safety mode).")
        if feagi_port is not None and feagi_port <= 0:
            raise ValueError("feagi_port must be a positive integer (no defaults in safety mode).")
        warn_no_effect(
            logger,
            motor_port=motor_port,
            registration_port=registration_port,
            transport=transport,
            api_port=api_port,
            feagi_http_timeout_s=feagi_http_timeout_s,
            heartbeat_interval_s=heartbeat_interval_s,
            heartbeat_join_timeout_s=heartbeat_join_timeout_s,
            auth_token_b64=auth_token_b64,
        )
        self._host = feagi_host
        self._port = feagi_port
        if agent_uuid is not None:
            self._agent_uuid = agent_uuid
        if agent_name is not None:
            self._agent_name = agent_name
        if connection_timeout_ms:
            self._timeout_s = connection_timeout_ms / 1000.0 * max(1, registration_retries or 1)
        self._apply_configuration()

    def _apply_configuration(self) -> None:
        if self._host is not None:
            name = _session_module.agent_name_of(self._agent_id)
            self._session.configure(
                host=self._host, port=self._port, name=name or None, agent_uuid=self._agent_uuid,
                agent_name=self._agent_name,
            )

    def register_agent(
        self,
        agent_id: str,
        agent_type: str = "sensory",
        capabilities: Optional[Dict[str, Any]] = None,
        agent_version: Optional[str] = None,
        controller_version: Optional[str] = None,
    ) -> bool:
        """
        Keep the agent descriptor, whose name FEAGI shows. FEAGI registers the
        agent at :meth:`connect`; the other arguments are not used.
        """
        if not agent_id:
            raise ValueError("agent_id must be provided as base64 AgentDescriptor.")
        try:
            raw = base64.b64decode(agent_id, validate=True)
        except (ValueError, binascii.Error) as exc:
            raise RuntimeError("agent_id must be a base64 AgentDescriptor (48 bytes).") from exc
        if len(raw) != 48:
            raise RuntimeError("agent_id must decode to 48 bytes (AgentDescriptor).")
        self._agent_id = agent_id
        self._apply_configuration()
        return True

    def register_input(self, input_instance: "BaseInput", group_id: Optional[int] = None) -> None:
        """Register an input (called by the input classes)."""
        automatic = group_id is None
        if automatic:
            group_id = self._next_group_id
        spec = input_instance._unit_spec(int(group_id))
        for other in self._session.units():
            if other.key == spec.key:  # A lower channel registered later must not drop the higher ones
                spec = replace(spec, channels=max(spec.channels, other.channels))
        self._session.check_add(spec)  # First: a refused sensor must leave nothing behind
        if input_instance.uses_image_processing:
            if self._vision_processor is None:
                from feagi.pns.vision_bridge import VisionProcessor

                self._vision_processor = VisionProcessor(self._session)
            input_instance._register_with_cache(self._vision_processor.cache, group_id)
        self._session.add_unit(spec)
        if automatic:
            self._next_group_id += 1
        input_instance._mark_registered(group_id)
        self._inputs.append(input_instance)

    def register_cortical_areas(self, cortical_area_ids: List[str]) -> None:
        raise not_supported("stimulating areas by ID")

    def send_raw_bytes(self, binary_data: bytes) -> None:
        raise not_supported("stimulating areas by ID")

    def connect(self) -> None:
        """Register with FEAGI. Raises ``RuntimeError`` when FEAGI does not take it."""
        if self._host is None:
            raise RuntimeError("brain_input.configure(...) must be called before connect().")
        self._apply_configuration()
        self._session.join("input", self._timeout_s)
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False
        self._session.leave("input")
        logger.info("[DISCONN] Disconnected from FEAGI")

    def send(self) -> None:
        """Write every input's current value and send the new ones."""
        if not self._connected:
            raise RuntimeError("Not connected to FEAGI. Call brain_input.connect() first.")
        start = time.perf_counter()
        self._notify("on_send_start", {"timestamp": datetime.now(), "input_count": len(self._inputs)})
        try:
            for item in self._inputs:
                if item.uses_image_processing:
                    item._write_to_cache(self._vision_processor.cache)
                    if item._has_value():
                        self._vision_processor.written("SegmentedVision", item.group_id)
                else:
                    item._write_to_cache(self._session)
            if self._vision_processor is not None:
                self._vision_processor.flush()
            self._session.send()
        except Exception as error:
            for monitor in self._monitors:
                try:
                    monitor.on_error(error, {"operation": "send", "stage": "processing"})
                except Exception:
                    pass
            raise
        self._notify(
            "on_send_complete",
            {"timestamp": datetime.now(), "duration_ms": (time.perf_counter() - start) * 1000.0},
        )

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

    def get_input_count(self) -> int:
        return len(self._inputs)

    def is_connected(self) -> bool:
        return self._connected

    def is_registered(self) -> bool:
        """True while FEAGI holds the registration."""
        return self._session.is_connected

    def get_registration_info(self) -> Optional[Dict[str, Any]]:
        if not self.is_registered():
            return None
        return {"agent_id": self._agent_id, "success": True}


# Global singleton instance
brain_input = BrainInput()
