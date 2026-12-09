from opendbc.car.can_definitions import CanData
from opendbc.sunnypilot.car.tesla.dynamic_acc_debug import log_dynamic_acc
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


SWITCH_STATUS_ADDRESS = 0x3C2
VEHICLE_BUS = 1
TEMPLATE_MAX_AGE_NS = 1_500_000_000
MIN_TX_INTERVAL_NS = 500_000_000
FEEDBACK_TIMEOUT_NS = 1_200_000_000
FEEDBACK_RETRY_COOLDOWN_NS = 2_000_000_000
MAX_FEEDBACK_RETRIES = 2
TARGET_STABLE_NS = 500_000_000
KPH_TO_MS = 1.0 / 3.6
MPH_TO_MS = 0.44704


def create_speed_wheel_frame(template: bytes, tick: int) -> bytes:
  if len(template) != 8 or (template[0] & 0x03) != 1 or (template[3] & 0x3F) != 0:
    raise ValueError("Tesla speed-wheel template must be an idle 0x3C2 mux-1 frame")
  if tick not in (-5, -1, 1, 5):
    raise ValueError("Tesla speed-wheel tick must be -5, -1, +1, or +5")

  data = bytearray(template)
  data[3] = (data[3] & 0xC0) | (tick & 0x3F)
  return bytes(data)


class TeslaSpeedLimitController:
  def __init__(self, CP_SP):
    self.configured = bool(CP_SP.flags & TeslaFlagsSP.AUTO_SPEED_LIMIT)
    self.last_tx_nanos = 0
    self.pending_since_nanos = 0
    self.pending_direction = 0
    self.pending_step = 0
    self.pending_speed_display = 0
    self.planned_target_display = 0
    self.current_display = 0
    self.target_display = 0
    self.remaining_steps = 0
    self.feedback_blocked_signature = None
    self.feedback_retry_after_nanos = 0
    self.feedback_retry_count = 0
    self.manual_adjustment_counter_seen = None
    self.resume_gesture_counter_seen = None
    self.manual_override_active = False
    self.manual_resume_feedback_guard_until_nanos = 0
    self.last_current_display = None
    self.target_change_nanos = 0
    self.target_stabilizing = False
    self.sp_enabled_prev = False
    self.assist_enabled_prev = False

  def _reset_pending(self) -> None:
    self.pending_since_nanos = 0
    self.pending_direction = 0
    self.pending_step = 0

  def _clear_manual_override(self, reason: str) -> None:
    if self.manual_override_active:
      self.manual_override_active = False
      log_dynamic_acc("speed_limit_controller", "manual_speed_override_cleared", reason=reason)

  def _reset(self) -> None:
    # Target loss, braking and AP gating must not clear driver override.
    self._reset_pending()
    self.remaining_steps = 0
    self.feedback_blocked_signature = None
    self.feedback_retry_after_nanos = 0
    self.feedback_retry_count = 0
    self.last_current_display = None
    self.planned_target_display = 0
    self.target_change_nanos = 0
    self.target_stabilizing = False

  def _sync_manual_counters(self, CS) -> tuple[bool, bool]:
    manual_counter = int(getattr(CS, "tesla_manual_speed_adjustment_counter", 0))
    resume_counter = int(getattr(CS, "tesla_speed_auto_resume_gesture_counter", 0))
    if self.manual_adjustment_counter_seen is None:
      self.manual_adjustment_counter_seen = manual_counter
      self.resume_gesture_counter_seen = resume_counter
      return False, False

    manual_changed = manual_counter != self.manual_adjustment_counter_seen
    resume_changed = resume_counter != self.resume_gesture_counter_seen
    self.manual_adjustment_counter_seen = manual_counter
    self.resume_gesture_counter_seen = resume_counter
    return manual_changed, resume_changed

  @staticmethod
  def _to_display_speed(speed_ms: float, speed_units: str) -> int:
    unit_ms = MPH_TO_MS if speed_units == "MPH" else KPH_TO_MS
    return int(max(0.0, speed_ms) / unit_ms + 0.5)

  def update(self, CC, CS, now_nanos: int) -> list[CanData]:
    manual_changed, resume_changed = self._sync_manual_counters(CS)
    sp_started = CC.enabled and not self.sp_enabled_prev
    self.sp_enabled_prev = bool(CC.enabled)
    # Keep user enablement separate from resolver validity: losing a limit is
    # not a settings toggle and must never resume a manually paused controller.
    assist_setting = getattr(CS, "tesla_speed_limit_assist_enabled", None)
    assist_enabled = bool(assist_setting if assist_setting is not None else
                          getattr(CS, "tesla_speed_limit_target_valid", False))
    assist_started = assist_setting is not None and assist_enabled and not self.assist_enabled_prev
    self.assist_enabled_prev = assist_enabled
    if sp_started or assist_started:
      self._clear_manual_override("sp_or_assist_enabled")
      self._reset()
      self.manual_resume_feedback_guard_until_nanos = now_nanos + FEEDBACK_TIMEOUT_NS

    manual_eligible = (self.configured and CC.enabled and assist_enabled and
                       CS.out.cruiseState.enabled and not CC.cruiseControl.cancel and
                       not getattr(CS, "tesla_autopilot_active", False))
    # Consume the physical resume gesture before checking target validity.
    # A manual wheel change can temporarily make SLA publish an invalid target;
    # dropping the counter in that window would leave override latched forever.
    if resume_changed:
      self.manual_resume_feedback_guard_until_nanos = now_nanos + FEEDBACK_TIMEOUT_NS
      self._clear_manual_override("wheel_opposite_direction_gesture")
    elif manual_changed and manual_eligible and not sp_started and not assist_started:
      self.manual_resume_feedback_guard_until_nanos = 0
      if not self.manual_override_active:
        log_dynamic_acc("speed_limit_controller", "manual_speed_override")
      self.manual_override_active = True
      self._reset_pending()

    # Observe physical gestures even while transmission is gated. AP owns the
    # wheel controls while active, so synthetic ticks remain prohibited there.
    if (getattr(CS, "tesla_autopilot_active", False) or not self.configured or not CC.enabled or not assist_enabled or
        CC.cruiseControl.cancel or not CS.out.cruiseState.enabled):
      self._reset()
      return []

    if CS.out.brakePressed or not getattr(CS, "tesla_speed_limit_target_valid", False):
      self._reset()
      return []

    current_speed = float(CS.out.cruiseState.speedCluster)
    target_speed = float(CS.tesla_speed_limit_target)
    speed_units = str(getattr(CS, "tesla_speed_units", "KPH"))
    current_display = self._to_display_speed(current_speed, speed_units)
    target_display = self._to_display_speed(target_speed, speed_units)
    self.current_display = current_display
    self.target_display = target_display
    target_changed = target_display != self.planned_target_display
    if target_changed:
      # A target update must not abandon an already transmitted wheel step.
      # Wait for its instrument feedback (or timeout) before planning another.
      self.feedback_blocked_signature = None
      self.feedback_retry_after_nanos = 0
      self.feedback_retry_count = 0
      self.planned_target_display = target_display
      self.target_change_nanos = now_nanos
      # Wait for the complete resolver update before pressing the wheel. This
      # also covers the first valid target after engagement, where an
      # intermediate offset target must never produce a wrong-direction tick.
      self.target_stabilizing = True

    resume_feedback_guard_active = now_nanos < self.manual_resume_feedback_guard_until_nanos
    external_speed_change = (self.last_current_display is not None and current_display != self.last_current_display and
                             not self.pending_direction and self.feedback_blocked_signature is None and
                             not self.target_stabilizing and not resume_feedback_guard_active and
                             not target_changed and not manual_changed and not resume_changed)
    self.last_current_display = current_display
    if external_speed_change and not self.manual_override_active:
      self.manual_override_active = True
      log_dynamic_acc("speed_limit_controller", "manual_speed_override", current_display=current_display,
                      target_display=target_display, reason="external_max_change")

    if self.manual_override_active:
      self.remaining_steps = 0
      return []

    if self.target_stabilizing:
      if now_nanos - self.target_change_nanos < TARGET_STABLE_NS:
        self.remaining_steps = target_display - current_display
        return []
      self.target_stabilizing = False

    if self.pending_direction:
      feedback_delta = current_display - self.pending_speed_display
      # A +5/-5 wheel command is confirmed only when the displayed set speed
      # moves by the full requested amount. A partial movement is not a
      # completed step and must not release the pending command early.
      feedback_received = feedback_delta * self.pending_direction >= self.pending_step
      feedback_timed_out = now_nanos - self.pending_since_nanos >= FEEDBACK_TIMEOUT_NS
      if not feedback_received and not feedback_timed_out:
        return []
      self._reset_pending()
      if not feedback_received:
        # A timed-out command may still produce delayed/partial feedback.
        # Block all retries until the full cooldown expires, regardless of
        # changes in the displayed set speed.
        self.feedback_blocked_signature = True
        self.feedback_retry_after_nanos = now_nanos + FEEDBACK_RETRY_COOLDOWN_NS
        return []
      self.feedback_retry_after_nanos = 0
      self.feedback_retry_count = 0

    if self.feedback_blocked_signature:
      # Retry budget belongs to this target adjustment cycle, not to a
      # (target, current-speed) signature. Partial/delayed feedback must not
      # bypass the cooldown or reset the bounded retry count.
      if now_nanos < self.feedback_retry_after_nanos or self.feedback_retry_count >= MAX_FEEDBACK_RETRIES:
        return []
      self.feedback_retry_count += 1
      self.feedback_blocked_signature = None
      self.feedback_retry_after_nanos = 0

    self.remaining_steps = target_display - current_display
    if self.remaining_steps == 0:
      return []
    if self.last_tx_nanos and now_nanos - self.last_tx_nanos < MIN_TX_INTERVAL_NS:
      return []

    template = getattr(CS, "tesla_speed_button_template", None)
    template_nanos = int(getattr(CS, "tesla_speed_button_template_nanos", 0))
    if template is None or now_nanos - template_nanos > TEMPLATE_MAX_AGE_NS:
      return []

    direction = 1 if self.remaining_steps > 0 else -1
    # Use a five-unit wheel tick when the remaining gap is at least 5.
    step = 5 if abs(self.remaining_steps) >= 5 else 1
    data = create_speed_wheel_frame(template, direction * step)
    self.last_tx_nanos = now_nanos
    self.pending_since_nanos = now_nanos
    self.pending_direction = direction
    self.pending_speed_display = current_display
    self.pending_step = step
    return [CanData(SWITCH_STATUS_ADDRESS, data, VEHICLE_BUS)]
