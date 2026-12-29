"""
FEAGI agent health monitor.

Reads FEAGI's health over HTTP, tells what changed between two readings, and
says whether a controller should register anew. A controller calls ``tick()``
once per cycle and, when told to, calls ``brain_output.reconnect()`` (or the
agent client's ``reconnect()``) itself. The monitor never reconnects.

The connection to FEAGI reconnects by itself after a loss. This monitor is kept
for controllers that also register anew when FEAGI's brain or session changes.

@cursor:critical-path
"""

from __future__ import annotations

import json
import logging
import urllib.request
from dataclasses import dataclass
from typing import List, Optional

logger = logging.getLogger("feagi.pns.health_monitor")

#: Failures allowed when a caller wants no limit
_NO_LIMIT = 2**32 - 1


@dataclass(frozen=True)
class FeagiHealthSnapshot:
    """What one reading of FEAGI's health says."""

    feagi_session: Optional[int]
    genome_num: Optional[int]
    genome_timestamp: Optional[int]
    genome_loading: bool
    genome_availability: bool
    brain_readiness: bool


@dataclass(frozen=True, repr=False)
class FeagiHealthEvent:
    """
    A change between two readings. ``kind`` is one of ``feagi_unreachable``,
    ``feagi_back_online``, ``session_changed``, ``genome_changed``,
    ``genome_load_started``, ``genome_load_completed``, ``brain_ready`` and
    ``brain_lost``.
    """

    kind: str
    old_session: Optional[int] = None
    new_session: Optional[int] = None
    old_genome_num: Optional[int] = None
    new_genome_num: Optional[int] = None
    old_genome_timestamp: Optional[int] = None
    new_genome_timestamp: Optional[int] = None

    def __repr__(self) -> str:
        name = "".join(part.capitalize() for part in self.kind.split("_"))
        fields = ", ".join(
            f"{key}={value}"
            for key, value in vars(self).items()
            if key != "kind" and value is not None
        )
        return f"FeagiHealthEvent({name}({fields}))"


class FeagiHealthWatcher:
    """Turns successive readings into events."""

    def __init__(self) -> None:
        self._last: Optional[FeagiHealthSnapshot] = None
        self._reachable = False
        self._observed = False

    def has_baseline(self) -> bool:
        return self._observed

    def is_reachable(self) -> bool:
        return self._reachable

    def last_snapshot(self) -> Optional[FeagiHealthSnapshot]:
        return self._last

    def observe(self, snapshot: FeagiHealthSnapshot) -> List[FeagiHealthEvent]:
        """Take a reading that succeeded."""
        events: List[FeagiHealthEvent] = []
        if self._observed and not self._reachable:
            events.append(FeagiHealthEvent("feagi_back_online"))
        old = self._last
        if old is not None:
            if (
                old.feagi_session is not None
                and snapshot.feagi_session is not None
                and old.feagi_session != snapshot.feagi_session
            ):
                events.append(
                    FeagiHealthEvent(
                        "session_changed",
                        old_session=old.feagi_session,
                        new_session=snapshot.feagi_session,
                    )
                )
            if (old.genome_num, old.genome_timestamp) != (
                snapshot.genome_num,
                snapshot.genome_timestamp,
            ):
                events.append(
                    FeagiHealthEvent(
                        "genome_changed",
                        old_genome_num=old.genome_num,
                        new_genome_num=snapshot.genome_num,
                        old_genome_timestamp=old.genome_timestamp,
                        new_genome_timestamp=snapshot.genome_timestamp,
                    )
                )
            if old.genome_loading != snapshot.genome_loading:
                events.append(
                    FeagiHealthEvent(
                        "genome_load_started"
                        if snapshot.genome_loading
                        else "genome_load_completed"
                    )
                )
            if old.brain_readiness != snapshot.brain_readiness:
                events.append(
                    FeagiHealthEvent(
                        "brain_ready" if snapshot.brain_readiness else "brain_lost"
                    )
                )
        self._last = snapshot
        self._reachable = True
        self._observed = True
        return events

    def observe_unreachable(self) -> List[FeagiHealthEvent]:
        """Take a reading that failed."""
        events = (
            [FeagiHealthEvent("feagi_unreachable")]
            if self._observed and self._reachable
            else []
        )
        self._reachable = False
        self._observed = True
        return events


@dataclass(frozen=True)
class FeagiRecoveryTrigger:
    """A reason to register anew. Built with the three static methods."""

    kind: str
    event: Optional[FeagiHealthEvent] = None

    @staticmethod
    def health(event: FeagiHealthEvent) -> "FeagiRecoveryTrigger":
        return FeagiRecoveryTrigger("health", event)

    @staticmethod
    def transport_send_failed() -> "FeagiRecoveryTrigger":
        return FeagiRecoveryTrigger("transport_send_failed")

    @staticmethod
    def not_registered() -> "FeagiRecoveryTrigger":
        """Pass it on every tick while not registered, so a failed attempt is retried."""
        return FeagiRecoveryTrigger("not_registered")


@dataclass(frozen=True)
class FeagiReconnectPolicyConfig:
    """Every value is required."""

    cooldown_ms: int
    max_consecutive_failures: int
    trigger_on_session_changed: bool
    trigger_on_genome_changed: bool
    trigger_on_genome_load_completed: bool
    trigger_on_back_online: bool
    trigger_on_brain_ready: bool
    trigger_on_transport_send_failed: bool


@dataclass(frozen=True)
class FeagiReconnectDecision:
    """``kind`` is ``skip``, ``attempt_now``, ``retry_after`` or ``give_up``."""

    kind: str
    reason: Optional[str] = None
    wait_ms: Optional[int] = None
    consecutive_failures: Optional[int] = None

    def is_attempt_now(self) -> bool:
        return self.kind == "attempt_now"

    def is_skip(self) -> bool:
        return self.kind == "skip"

    def is_retry_after(self) -> bool:
        return self.kind == "retry_after"

    def is_give_up(self) -> bool:
        return self.kind == "give_up"


def _event_reason(config: FeagiReconnectPolicyConfig, event: FeagiHealthEvent) -> Optional[str]:
    """Why this event asks for a new registration, or None when it does not."""
    if event.kind == "session_changed" and config.trigger_on_session_changed:
        return f"feagi session changed ({event.old_session} -> {event.new_session})"
    if event.kind == "genome_changed" and config.trigger_on_genome_changed:
        return (
            f"genome changed (num: {event.old_genome_num} -> {event.new_genome_num}, "
            f"ts: {event.old_genome_timestamp} -> {event.new_genome_timestamp})"
        )
    if event.kind == "genome_load_completed" and config.trigger_on_genome_load_completed:
        return "genome load completed"
    if event.kind == "feagi_back_online" and config.trigger_on_back_online:
        return "feagi back online"
    if event.kind == "brain_ready" and config.trigger_on_brain_ready:
        return "brain ready"
    return None


class FeagiReconnectPolicy:
    """Says when to register anew. It reads no clock: the caller gives the time."""

    def __init__(self, config: FeagiReconnectPolicyConfig) -> None:
        self._config = config
        self._last_attempt_at_ms: Optional[int] = None
        self._failures = 0
        self._pending: Optional[str] = None

    @property
    def consecutive_failures(self) -> int:
        return self._failures

    @property
    def last_attempt_at_ms(self) -> Optional[int]:
        return self._last_attempt_at_ms

    def _first_reason(self, triggers: List[FeagiRecoveryTrigger]) -> Optional[str]:
        for trigger in triggers:
            if trigger.kind == "not_registered":
                return "client not registered"
            if trigger.kind == "transport_send_failed":
                if self._config.trigger_on_transport_send_failed:
                    return "transport send failed"
            elif trigger.event is not None:
                reason = _event_reason(self._config, trigger.event)
                if reason is not None:
                    return reason
        return None

    def decide(self, triggers: List[FeagiRecoveryTrigger], now_ms: int) -> FeagiReconnectDecision:
        limit = self._config.max_consecutive_failures
        if limit != _NO_LIMIT and self._failures >= limit:
            return FeagiReconnectDecision("give_up", consecutive_failures=self._failures)
        reason = self._first_reason(triggers) or self._pending
        if reason is None:
            return FeagiReconnectDecision("skip")
        if self._last_attempt_at_ms is not None:
            elapsed = max(0, now_ms - self._last_attempt_at_ms)
            if elapsed < self._config.cooldown_ms:
                self._pending = reason
                return FeagiReconnectDecision(
                    "retry_after", reason=reason, wait_ms=self._config.cooldown_ms - elapsed
                )
        self._pending = None
        self._last_attempt_at_ms = now_ms
        return FeagiReconnectDecision("attempt_now", reason=reason)

    def record_attempt_succeeded(self) -> None:
        self._failures = 0

    def record_attempt_failed(self) -> None:
        self._failures = min(self._failures + 1, _NO_LIMIT)

    def reset(self) -> None:
        self._last_attempt_at_ms = None
        self._failures = 0
        self._pending = None


@dataclass(frozen=True)
class FeagiHealthFetchConfig:
    feagi_api_host: str
    feagi_api_port: int
    timeout_ms: int


def fetch_health_snapshot_blocking(
    feagi_api_host: str,
    feagi_api_port: int,
    timeout_ms: int,
) -> FeagiHealthSnapshot:
    """
    Read FEAGI's ``/v1/system/health_check``. Raises ``RuntimeError`` when FEAGI
    does not answer or the answer cannot be read. No argument has a default.
    """
    url = f"http://{feagi_api_host}:{feagi_api_port}/v1/system/health_check"
    try:
        with urllib.request.urlopen(url, timeout=timeout_ms / 1000.0) as response:
            data = json.load(response)
        flags = [data[k] for k in ("genome_loading", "genome_availability", "brain_readiness")]
        if not all(isinstance(flag, bool) for flag in flags):
            raise ValueError("a health value is not true or false")
        return FeagiHealthSnapshot(
            data.get("feagi_session"),
            data.get("genome_num"),
            data.get("genome_timestamp"),
            *flags,
        )
    except (OSError, ValueError, KeyError, TypeError) as exc:
        raise RuntimeError(f"health_check failed: {exc}") from exc


@dataclass(frozen=True)
class FeagiHealthMonitorTickResult:
    """
    Outcome of a single :meth:`FeagiHealthMonitor.tick` call.

    Attributes:
        decision: The :class:`FeagiReconnectDecision` returned by the
            policy. Use ``decision.is_attempt_now()`` /
            ``decision.is_give_up()`` etc. to branch.
        events: List of :class:`FeagiHealthEvent` observed this tick. May
            be empty (no transitions, or first observation establishing a
            baseline). Useful for telemetry/logging.
        snapshot_fetched: ``True`` if the underlying HTTP fetch succeeded
            this tick. ``False`` if the watcher recorded an unreachable.
        fetch_error: Stringified exception if the fetch failed; ``None``
            otherwise.
    """

    decision: FeagiReconnectDecision
    events: list
    snapshot_fetched: bool
    fetch_error: Optional[str]


class FeagiHealthMonitor:
    """
    A watcher and a reconnect policy in one object that a controller can call once per main-loop
    iteration.

    The class **does not** perform reconnects itself: a tick returns a
    decision object and the controller decides whether to invoke
    :meth:`feagi.pns.brain_output.BrainOutput.reconnect`. This keeps the
    session lifecycle in the controller's hands while the decision stays
    in one place.

    Construction requires every threshold explicitly (no defaults), per
    the project-wide central-configuration policy.
    """

    def __init__(
        self,
        *,
        feagi_api_host: str,
        feagi_api_port: int,
        fetch_timeout_ms: int,
        cooldown_ms: int,
        max_consecutive_failures: int,
        trigger_on_session_changed: bool,
        trigger_on_genome_changed: bool,
        trigger_on_genome_load_completed: bool,
        trigger_on_back_online: bool,
        trigger_on_brain_ready: bool,
        trigger_on_transport_send_failed: bool,
    ) -> None:
        if cooldown_ms < 0:
            raise ValueError("cooldown_ms must be >= 0")
        if max_consecutive_failures < 0:
            raise ValueError("max_consecutive_failures must be >= 0")
        if fetch_timeout_ms <= 0:
            raise ValueError("fetch_timeout_ms must be > 0")

        self._fetch_config = FeagiHealthFetchConfig(
            feagi_api_host, feagi_api_port, fetch_timeout_ms
        )
        self._watcher = FeagiHealthWatcher()
        self._policy = FeagiReconnectPolicy(
            FeagiReconnectPolicyConfig(
                cooldown_ms,
                max_consecutive_failures,
                trigger_on_session_changed,
                trigger_on_genome_changed,
                trigger_on_genome_load_completed,
                trigger_on_back_online,
                trigger_on_brain_ready,
                trigger_on_transport_send_failed,
            )
        )

    @property
    def watcher(self) -> FeagiHealthWatcher:
        return self._watcher

    @property
    def policy(self) -> FeagiReconnectPolicy:
        return self._policy

    def tick(
        self,
        *,
        now_ms: int,
        transport_send_failed: bool = False,
        not_registered: bool = False,
    ) -> FeagiHealthMonitorTickResult:
        """
        Fetch a fresh FEAGI health snapshot, feed it to the watcher, and
        ask the policy whether the controller should reconnect now.

        Args:
            now_ms: Monotonic millisecond clock value supplied by the
                caller (the policy never reads time itself).
            transport_send_failed: ``True`` if the controller's IO loop
                observed a non-transient transport send failure since the
                last tick. Becomes a one-shot ``TransportSendFailed``
                trigger inside the policy.
            not_registered: ``True`` while the agent client reports that it
                is not registered with FEAGI. Pass it on **every** tick while
                that holds: it is a level trigger, so a failed or deferred
                reconnect attempt is asked about again on the next tick and
                the policy's cooldown and max-failure rules decide when it
                runs. Health transitions and send failures stay one-shot.

        Returns:
            A :class:`FeagiHealthMonitorTickResult` describing what was
            observed and what the policy decided.
        """
        fetch_error: Optional[str] = None
        snapshot_fetched = False
        try:
            config = self._fetch_config
            snapshot = fetch_health_snapshot_blocking(
                config.feagi_api_host, config.feagi_api_port, config.timeout_ms
            )
            events = list(self._watcher.observe(snapshot))
            snapshot_fetched = True
        except Exception as exc:  # noqa: BLE001 - want any fetch error
            fetch_error = str(exc)
            events = list(self._watcher.observe_unreachable())

        triggers = [FeagiRecoveryTrigger.health(event) for event in events]
        if transport_send_failed:
            triggers.append(FeagiRecoveryTrigger.transport_send_failed())
        if not_registered:
            triggers.append(FeagiRecoveryTrigger.not_registered())

        decision = self._policy.decide(triggers, now_ms)
        return FeagiHealthMonitorTickResult(
            decision=decision,
            events=events,
            snapshot_fetched=snapshot_fetched,
            fetch_error=fetch_error,
        )

    def record_attempt_succeeded(self) -> None:
        """Inform the policy that the most recent reconnect attempt succeeded."""
        self._policy.record_attempt_succeeded()

    def record_attempt_failed(self) -> None:
        """Inform the policy that the most recent reconnect attempt failed."""
        self._policy.record_attempt_failed()

    def reset_policy(self) -> None:
        """Forget cooldown/failure state (e.g. after a manual reconnect)."""
        self._policy.reset()


__all__ = [
    "FeagiHealthEvent",
    "FeagiHealthFetchConfig",
    "FeagiHealthMonitor",
    "FeagiHealthMonitorTickResult",
    "FeagiHealthSnapshot",
    "FeagiHealthWatcher",
    "FeagiReconnectDecision",
    "FeagiReconnectPolicy",
    "FeagiReconnectPolicyConfig",
    "FeagiRecoveryTrigger",
    "fetch_health_snapshot_blocking",
]
