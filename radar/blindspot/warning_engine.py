"""Independent warning decision engine with hysteresis, fault alerts, and buzzer hook.

NOTE: This module drives driver-assistance visual/dashboard/buzzer alerts ONLY.
It does NOT connect to vehicle braking, steering, or throttle systems.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
import logging
from typing import Optional

from blindspot.risk_assessment import FrameRiskAssessment
from blindspot.safety_rules import (
    MeasurementReliabilityState,
    RiskLevel,
    WarningRuleConfig,
)
from radar.radar_models import SourceMode


logger = logging.getLogger("blindspot_ai.warning")


class WarningType(str, Enum):
    """Prioritized driver-assistance and system diagnostic alert categories."""

    NONE = "NONE"
    LOW_ADVISORY = "LOW_ADVISORY"
    MEDIUM_CAUTION = "MEDIUM_CAUTION"
    HIGH_WARNING = "HIGH_WARNING"
    EMERGENCY = "EMERGENCY"
    STALE_DATA = "STALE_DATA"
    SENSOR_FAULT = "SENSOR_FAULT"


class VisualWarningState(str, Enum):
    """UI visual indicator state."""

    CLEAR = "CLEAR"
    ADVISORY = "ADVISORY"
    CAUTION = "CAUTION"
    WARNING = "WARNING"
    EMERGENCY = "EMERGENCY"
    FAULT_OR_STALE = "FAULT_OR_STALE"


class BuzzerPattern(str, Enum):
    """Abstract audible alert patterns."""

    OFF = "OFF"
    SINGLE_CHIME = "SINGLE_CHIME"
    INTERMITTENT_BEEP = "INTERMITTENT_BEEP"
    FAST_PULSE = "FAST_PULSE"
    CONTINUOUS_EMERGENCY = "CONTINUOUS_EMERGENCY"
    FAULT_TONE = "FAULT_TONE"


class BuzzerInterface(ABC):
    """Hardware-independent audible warning interface abstraction."""

    @abstractmethod
    def set_pattern(self, pattern: BuzzerPattern) -> None:
        """Update active buzzer pattern."""

    @abstractmethod
    def stop(self) -> None:
        """Silence buzzer on shutdown."""


class NoOpBuzzer(BuzzerInterface):
    """Silent buzzer implementation used in headless or evaluation runs."""

    def set_pattern(self, pattern: BuzzerPattern) -> None:
        pass

    def stop(self) -> None:
        pass


class SimulatedBuzzer(BuzzerInterface):
    """Records buzzer state transitions for simulation, dashboard, and tests."""

    def __init__(self) -> None:
        self.current_pattern: BuzzerPattern = BuzzerPattern.OFF
        self.history: list[BuzzerPattern] = []

    def set_pattern(self, pattern: BuzzerPattern) -> None:
        if pattern != self.current_pattern:
            self.current_pattern = pattern
            self.history.append(pattern)

    def stop(self) -> None:
        self.set_pattern(BuzzerPattern.OFF)


@dataclass
class WarningEvent:
    """Logged warning transition event."""

    timestamp: float
    warning_type: WarningType
    event_action: str  # "ACTIVATED", "ESCALATED", "RELEASED", "FAULT"
    message: str
    source_mode: SourceMode


@dataclass
class WarningDecision:
    """Output state produced by WarningEngine on each frame."""

    frame_id: int
    timestamp: float
    source_mode: SourceMode
    warning_active: bool
    warning_type: WarningType
    visual_state: VisualWarningState
    buzzer_pattern: BuzzerPattern
    emergency_active: bool
    sensor_fault_warning: bool
    stale_data_warning: bool
    risk_level: RiskLevel
    message: str
    new_event_emitted: bool = False
    suppressed_duplicates: int = 0
    events: list[WarningEvent] = field(default_factory=list)


class WarningEngine:
    """Stateful warning manager with persistence, release hysteresis, and deduplication."""

    _PRIORITY = {
        WarningType.NONE: 0,
        WarningType.LOW_ADVISORY: 1,
        WarningType.MEDIUM_CAUTION: 2,
        WarningType.HIGH_WARNING: 3,
        WarningType.STALE_DATA: 4,
        WarningType.SENSOR_FAULT: 5,
        WarningType.EMERGENCY: 6,
    }

    def __init__(
        self,
        config: Optional[WarningRuleConfig] = None,
        buzzer: Optional[BuzzerInterface] = None,
    ) -> None:
        self.config = config if config is not None else WarningRuleConfig()
        self.config.validate()
        self.buzzer: BuzzerInterface = buzzer if buzzer is not None else NoOpBuzzer()

        self._active_warning: WarningType = WarningType.NONE
        self._pending_hazard_start_s: Optional[float] = None
        self._clear_start_s: Optional[float] = None
        self._suppressed_duplicates = 0
        self.event_log: list[WarningEvent] = []

    def reset(self) -> None:
        """Reset warning state machine and silence buzzer."""
        self._active_warning = WarningType.NONE
        self._pending_hazard_start_s = None
        self._clear_start_s = None
        self._suppressed_duplicates = 0
        self.event_log.clear()
        self.buzzer.stop()

    def _map_desired_warning(self, risk: FrameRiskAssessment) -> WarningType:
        if risk.reliability_state == MeasurementReliabilityState.SENSOR_FAULT:
            return WarningType.SENSOR_FAULT
        if risk.reliability_state == MeasurementReliabilityState.INVALID_MEASUREMENT:
            return WarningType.SENSOR_FAULT
        if risk.reliability_state == MeasurementReliabilityState.STALE_DATA:
            return WarningType.STALE_DATA

        if risk.overall_risk == RiskLevel.CRITICAL:
            return WarningType.EMERGENCY
        if risk.overall_risk == RiskLevel.HIGH and RiskLevel.HIGH >= self.config.minimum_warning_risk:
            return WarningType.HIGH_WARNING
        if risk.overall_risk == RiskLevel.MEDIUM and RiskLevel.MEDIUM >= self.config.minimum_warning_risk:
            return WarningType.MEDIUM_CAUTION
        if risk.overall_risk == RiskLevel.LOW and RiskLevel.LOW >= self.config.minimum_warning_risk:
            return WarningType.LOW_ADVISORY
        return WarningType.NONE

    @staticmethod
    def _visual_and_buzzer(wtype: WarningType) -> tuple[VisualWarningState, BuzzerPattern]:
        mapping = {
            WarningType.NONE: (VisualWarningState.CLEAR, BuzzerPattern.OFF),
            WarningType.LOW_ADVISORY: (VisualWarningState.ADVISORY, BuzzerPattern.SINGLE_CHIME),
            WarningType.MEDIUM_CAUTION: (VisualWarningState.CAUTION, BuzzerPattern.INTERMITTENT_BEEP),
            WarningType.HIGH_WARNING: (VisualWarningState.WARNING, BuzzerPattern.FAST_PULSE),
            WarningType.EMERGENCY: (VisualWarningState.EMERGENCY, BuzzerPattern.CONTINUOUS_EMERGENCY),
            WarningType.STALE_DATA: (VisualWarningState.FAULT_OR_STALE, BuzzerPattern.FAULT_TONE),
            WarningType.SENSOR_FAULT: (VisualWarningState.FAULT_OR_STALE, BuzzerPattern.FAULT_TONE),
        }
        return mapping[wtype]

    def update(self, risk: FrameRiskAssessment) -> WarningDecision:
        """Evaluate warning activation, persistence, release, priority, and deduplication."""
        ts = risk.timestamp
        desired = self._map_desired_warning(risk)
        emitted_events: list[WarningEvent] = []
        new_event = False

        # Faults, stale data, and immediate-emergency bypass activation delay
        is_fault_or_stale = desired in (WarningType.SENSOR_FAULT, WarningType.STALE_DATA)
        immediate = is_fault_or_stale or (
            desired == WarningType.EMERGENCY and self.config.emergency_immediate_activation
        )

        if desired != WarningType.NONE:
            self._clear_start_s = None
            if self._active_warning == WarningType.NONE:
                if self._pending_hazard_start_s is None:
                    self._pending_hazard_start_s = ts
                elapsed = ts - self._pending_hazard_start_s
                if immediate or elapsed >= self.config.persistence_time_s:
                    self._active_warning = desired
                    self._pending_hazard_start_s = None
                    action = "FAULT" if is_fault_or_stale else "ACTIVATED"
                    ev = WarningEvent(
                        timestamp=ts,
                        warning_type=desired,
                        event_action=action,
                        message=risk.explanation,
                        source_mode=risk.source_mode,
                    )
                    self.event_log.append(ev)
                    emitted_events.append(ev)
                    new_event = True
                    logger.warning("Warning %s: %s | %s", action, desired.value, risk.explanation)
            elif desired != self._active_warning:
                # Escalate immediately if desired priority is higher, or switch on fault/de-escalation
                if self._PRIORITY[desired] > self._PRIORITY[self._active_warning]:
                    self._active_warning = desired
                    action = "FAULT" if is_fault_or_stale else "ESCALATED"
                    ev = WarningEvent(
                        timestamp=ts,
                        warning_type=desired,
                        event_action=action,
                        message=risk.explanation,
                        source_mode=risk.source_mode,
                    )
                    self.event_log.append(ev)
                    emitted_events.append(ev)
                    new_event = True
                    logger.warning("Warning %s: %s | %s", action, desired.value, risk.explanation)
                else:
                    # Active hazard persists while desired dropped to lower non-NONE tier:
                    # update active tier cleanly without false duplicate activation
                    self._active_warning = desired
            else:
                if self.config.suppress_duplicate_warnings:
                    self._suppressed_duplicates += 1
        else:
            # No hazard detected -> reset activation timer and run release hysteresis
            self._pending_hazard_start_s = None
            if self._active_warning != WarningType.NONE:
                if self._clear_start_s is None:
                    self._clear_start_s = ts
                if (ts - self._clear_start_s) >= self.config.release_time_s:
                    prev = self._active_warning
                    self._active_warning = WarningType.NONE
                    self._clear_start_s = None
                    ev = WarningEvent(
                        timestamp=ts,
                        warning_type=prev,
                        event_action="RELEASED",
                        message="Hazard cleared past release hysteresis.",
                        source_mode=risk.source_mode,
                    )
                    self.event_log.append(ev)
                    emitted_events.append(ev)
                    new_event = True
                    logger.info("Warning RELEASED: %s at t=%.2fs", prev.value, ts)

        visual_state, buzzer_pattern = self._visual_and_buzzer(self._active_warning)
        self.buzzer.set_pattern(buzzer_pattern)

        return WarningDecision(
            frame_id=risk.frame_id,
            timestamp=ts,
            source_mode=risk.source_mode,
            warning_active=self._active_warning != WarningType.NONE,
            warning_type=self._active_warning,
            visual_state=visual_state,
            buzzer_pattern=buzzer_pattern,
            emergency_active=self._active_warning == WarningType.EMERGENCY,
            sensor_fault_warning=self._active_warning == WarningType.SENSOR_FAULT,
            stale_data_warning=self._active_warning == WarningType.STALE_DATA,
            risk_level=risk.overall_risk,
            message=risk.explanation,
            new_event_emitted=new_event,
            suppressed_duplicates=self._suppressed_duplicates,
            events=emitted_events,
        )

