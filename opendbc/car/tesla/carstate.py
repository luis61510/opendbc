import copy
import math
import time
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.tesla.teslacan import get_steer_ctrl_type
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_DISENGAGE_THRESHOLD, STEER_THRESHOLD, TeslaFlags

from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt

ButtonType = structs.CarState.ButtonEvent.Type
STEERING_KNUCKLE_ARM_LENGTH_M = 0.11


def blindspot_warning_active(value: int) -> bool:
  return blindspot_warning_level(value) > 0


def blindspot_warning_level(value: int) -> int:
  value = int(value)
  return value if value in (1, 2) else 0


class CarState(CarStateBase, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self.can_define = CANDefine(DBC[CP.carFingerprint][Bus.party])
    self.VM = VehicleModel(CP)
    self.shifter_values = self.can_define.dv["DI_systemStatus"]["DI_gear"]

    self.summon = False
    self.summon_prev = False
    self.cruise_override = False
    self.cruise_enabled_prev = False

    self.hands_on_level = 0
    self.prev_acc_state = 0
    self.prev_speed_control_state = 0
    self.das_control = None
    self.das_steering_control = None

    # Double-pull right-stalk handoff: release OP first, then leave a short
    # inhibit window for Tesla AP to become active. AP ownership itself is
    # handled by the subsequent AP-hybrid integration stage.
    self.stalk_down_prev = False
    self.last_stalk_down_ts = -10.0
    self.ap_stalk_handoff_until = -10.0
    self.ap_stalk_handoff_started = -10.0
    self.ap_stalk_handoff_disengaging = False
    self.ap_stalk_takeover_pending = False
    self.ap_stalk_takeover_active = False
    self.ap_stalk_lockout = False

  def update_ap_stalk_handoff(self, now: float, stalk_status: int, op_cruise_active: bool,
                              op_steering_active: bool, stock_ap_active: bool) -> bool:
    """Track the explicit AP request, OP pre-release, and post-AP OP lockout."""
    stalk_down = int(stalk_status) in (3, 4)  # DOWN_1 / DOWN_2
    stalk_down_rising = stalk_down and not self.stalk_down_prev
    self.stalk_down_prev = stalk_down

    # After an AP session, one deliberate DOWN pull is the explicit opt-in to
    # return control to OP. It is not counted as the first half of an AP double-pull.
    if stalk_down_rising and self.ap_stalk_lockout and not stock_ap_active:
      self.ap_stalk_lockout = False
      self.ap_stalk_takeover_pending = False
      self.ap_stalk_takeover_active = False
      self.tesla_stock_lateral_active = False
      self._set_longitudinal_source("sp")
      self._ap_hybrid_exit_recovery_active = False
      self._ap_hybrid_exit_recovery_samples = 0
      self.last_stalk_down_ts = -10.0
      self.ap_stalk_handoff_until = -10.0
      self.ap_stalk_handoff_disengaging = False
      return False

    if stalk_down_rising:
      is_double_pull = (now - self.last_stalk_down_ts) <= 0.60
      self.last_stalk_down_ts = now
      # A double pull is an explicit request for stock AP even when OP was not
      # engaged. Panda must open both OEM passthrough paths after AP activates.
      if is_double_pull and not stock_ap_active:
        self.ap_stalk_takeover_pending = True
        self.ap_stalk_handoff_started = now
        self.ap_stalk_handoff_until = now + 2.5
        self.ap_stalk_handoff_disengaging = op_cruise_active or op_steering_active

    # AP active confirms the request. The AP session state machine now owns
    # both axes; the pre-release timer is no longer needed.
    if stock_ap_active and self.ap_stalk_takeover_pending:
      self.ap_stalk_takeover_pending = False
      self.ap_stalk_takeover_active = True
      self.ap_stalk_handoff_disengaging = False
      self.ap_stalk_handoff_until = -10.0
      return False

    if self.ap_stalk_takeover_pending and now >= self.ap_stalk_handoff_until:
      self.ap_stalk_takeover_pending = False
      self.ap_stalk_handoff_disengaging = False
      self.ap_stalk_handoff_until = -10.0

    if self.ap_stalk_handoff_disengaging:
      op_released = not op_cruise_active and not op_steering_active
      release_deadline = now - self.ap_stalk_handoff_started >= 0.5
      if op_released or release_deadline:
        self.ap_stalk_handoff_disengaging = False

    return (self.ap_stalk_takeover_pending or self.ap_stalk_handoff_disengaging or
            now < self.ap_stalk_handoff_until)

  def update_summon_state(self, summon_state: str, cruise_enabled: bool):
    summon_now = summon_state in ("ACTIVE", "COMPLETE", "SELFPARK_STARTED")
    if summon_now and not self.summon_prev and not self.cruise_enabled_prev:
      self.summon = True
    if not summon_now:
      self.summon = False
    self.summon_prev = summon_now
    self.cruise_enabled_prev = cruise_enabled

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # Vehicle speed
    ret.vEgoRaw = cp_party.vl["DI_speed"]["DI_vehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # Displayed speed: ~1% scale vs DI_vehicleSpeed, with half-unit hysteresis
    ui_speed_units = self.can_define.dv["DI_speed"]["DI_uiSpeedUnits"].get(int(cp_party.vl["DI_speed"]["DI_uiSpeedUnits"]), None)
    ui_speed_scale = 1.01
    if ui_speed_units == "DI_SPEED_KPH":
      ret.vEgoCluster = cp_party.vl["DI_speed"]["DI_uiSpeed"] * CV.KPH_TO_MS
    elif ui_speed_units == "DI_SPEED_MPH":
      ret.vEgoCluster = cp_party.vl["DI_speed"]["DI_uiSpeed"] * CV.MPH_TO_MS

    # Gas pedal
    ret.gasPressed = cp_party.vl["DI_speed"]["DI_accelPedalPressed"] == 1

    # Brake pedal
    ret.brakePressed = cp_party.vl["ESP_status"]["ESP_driverBrakeApply"] == 2

    # Steering wheel
    epas_status = cp_party.vl["EPAS3S_sysStatus"]
    self.hands_on_level = epas_status["EPAS3S_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS3S_internalSAS"]
    ret.steeringRateDeg = -cp_ap_party.vl["SCCM_steeringAngleSensor"]["SCCM_steeringAngleSpeed"]
    ret.steeringTorque = -epas_status["EPAS3S_torsionBarTorque"]
    # Convert rack force to estimated steering-wheel torque using static rack geometry only - as if EPS was not present
    ret.steeringTorqueEps = -epas_status["EPAS3S_steeringRackForce"] * STEERING_KNUCKLE_ARM_LENGTH_M / self.CP.steerRatio

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacStatus"].get(int(epas_status["EPAS3S_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    ret.steerFaultTemporary = eac_status == "EAC_INHIBITED"

    # Tesla EPS enforces steering disengagement on union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    eac_error_code = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacErrorCode"].get(int(epas_status["EPAS3S_eacErrorCode"]), None)
    eps_disengages = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")
    ret.steeringDisengage = eps_disengages or abs(ret.steeringTorque) > STEER_DISENGAGE_THRESHOLD

    # Cruise state
    cruise_state = self.can_define.dv["DI_state"]["DI_cruiseState"].get(int(cp_party.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)
    if speed_units in ("KPH", "MPH"):
      self.tesla_speed_units = speed_units

    # DI_autoparkState is used by Summon, not autopark (which uses DAS_autopilotState = ACTIVE_AUTOPARK)
    summon_state = self.can_define.dv["DI_state"]["DI_autoparkState"].get(int(cp_party.vl["DI_state"]["DI_autoparkState"]), None)
    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")
    self.cruise_override = cruise_state in ("OVERRIDE")
    self.update_summon_state(summon_state, cruise_enabled)

    # Match panda safety cruise engaged logic
    ret.cruiseState.enabled = cruise_enabled and not self.summon

    # Detect the physical right-stalk double DOWN gesture and release OP
    # before Tesla's native AP engagement sequence begins.
    autopilot_state = int(cp_ap_party.vl["DAS_status"]["DAS_autopilotState"])
    stock_ap_active = autopilot_state in (3, 4, 5, 6, 7, 8, 9)  # active / aborting / exiting
    epas_eac_state = int(epas_status["EPAS3S_eacStatus"])
    op_steering_active = epas_eac_state in (2, 4, 5) and not stock_ap_active
    stalk_handoff_block_op = False
    if Bus.adas in can_parsers:
      vehicle_parser = can_parsers[Bus.adas]
      if getattr(vehicle_parser, "can_valid", False):
        stalk_status = int(vehicle_parser.vl["SCCM_rightStalk"]["SCCM_rightStalkStatus"])
        stalk_handoff_block_op = self.update_ap_stalk_handoff(
          time.monotonic(), stalk_status, ret.cruiseState.enabled,
          op_steering_active, stock_ap_active,
        )
    if speed_units == "KPH":
      ret.cruiseState.speedCluster = cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS
    elif speed_units == "MPH":
      ret.cruiseState.speedCluster = cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS
    # compensate cruising speed to avoid tesla speedometer showing above the max set speed
    ret.cruiseState.speed = max(ret.cruiseState.speedCluster / ui_speed_scale, 1e-3)

    ret.cruiseState.available = cruise_state == "STANDBY" or ret.cruiseState.enabled
    ret.cruiseState.standstill = False  # This needs to be false, since we can resume from stop without sending anything special
    ret.standstill = cp_party.vl["ESP_B"]["ESP_vehicleStandstillSts"] == 1
    ret.accFaulted = cruise_state == "FAULT"

    acc_state = cp_ap_party.vl["DAS_control"]["DAS_accState"]
    button_events = [
      *create_button_events(
        acc_state,
        self.prev_acc_state,
        {13: ButtonType.cancel},
      ),
    ]
    self.prev_acc_state = acc_state

    if Bus.adas in can_parsers:
      try:
        stw_action = can_parsers[Bus.adas].vl["STW_ACTN_RQ"]
        speed_control_state = int(stw_action["SpdCtrlLvr_Stat"])
        button_events.extend(create_button_events(
          speed_control_state,
          self.prev_speed_control_state,
          {
            4: ButtonType.accelCruise,   # UP_2ND
            16: ButtonType.accelCruise,  # UP_1ST
            8: ButtonType.decelCruise,   # DN_2ND
            32: ButtonType.decelCruise,  # DN_1ST
          },
        ))
        self.prev_speed_control_state = speed_control_state
      except Exception:
        pass

    ret.buttonEvents = button_events

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_define.dv["DI_systemStatus"]["DI_gear"].get(int(cp_party.vl["DI_systemStatus"]["DI_gear"]), "DI_GEAR_INVALID")]
    # The Tesla PARTY DBC has a yaw quality flag but no numerical yaw signal.
    # This is a VehicleModel estimate from measured steering/speed, not a CAN
    # yaw measurement. Preserve reverse direction in the estimated motion.
    yaw_speed = -abs(ret.vEgoRaw) if ret.gearShifter == structs.CarState.GearShifter.reverse else ret.vEgoRaw
    ret.yawRate = 0.0 if ret.standstill else self.VM.yaw_rate(math.radians(ret.steeringAngleDeg), yaw_speed, 0.0)

    # Doors
    ret.doorOpen = cp_party.vl["UI_warning"]["anyDoorOpen"] == 1

    # Blinkers
    ret.leftBlinker = cp_party.vl["UI_warning"]["leftBlinkerBlinking"] in (1, 2)
    ret.rightBlinker = cp_party.vl["UI_warning"]["rightBlinkerBlinking"] in (1, 2)

    # Seatbelt
    ret.seatbeltUnlatched = cp_party.vl["UI_warning"]["buckleStatus"] != 1

    # Blindspot
    self.tesla_blindspot_left_level = blindspot_warning_level(cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearLeft"])
    self.tesla_blindspot_right_level = blindspot_warning_level(cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearRight"])
    ret.leftBlindspot = self.tesla_blindspot_left_level > 0
    ret.rightBlindspot = self.tesla_blindspot_right_level > 0

    # AEB
    ret.stockAeb = cp_ap_party.vl["DAS_control"]["DAS_aebEvent"] == 1

    # LKAS
    # On FSD 14+, ANGLE_CONTROL behavior changed to allow user winddown while actuating.
    # FSD switched from using ANGLE_CONTROL to LANE_KEEP_ASSIST to likely keep the old steering override disengage logic.
    # LKAS switched from LANE_KEEP_ASSIST to ANGLE_CONTROL to likely allow overriding LKAS events smoothly
    lkas_ctrl_type = get_steer_ctrl_type(self.CP.flags, 2)
    ret.stockLkas = cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"] == lkas_ctrl_type  # LANE_KEEP_ASSIST
    autopilot_state = int(cp_ap_party.vl["DAS_status"]["DAS_autopilotState"])
    # Block auxiliary button injection through active, aborting, and fault AP
    # states. Only the idle/available states 0..2 are safe for it to resume.
    self.tesla_autopilot_active = autopilot_state not in (0, 1, 2)
    suppress_invalid_lkas = self._ap_hybrid_lkas_suppressed(autopilot_state)

    # Stock Autosteer should be disengaged (includes FSD)
    # TODO: find for TESLA_MODEL_X and HW2.5 vehicles
    if not (self.CP.flags & TeslaFlags.MISSING_DAS_SETTINGS):
      ret.invalidLkasSetting = autopilot_state not in (0, 1, 2) # DISABLED, UNAVAILABLE, AVAILABLE

    # Buttons # ToDo: add Gap adjust button

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_party.vl["DAS_control"])
    self.das_steering_control = copy.copy(cp_ap_party.vl["DAS_steeringControl"])

    # Keep the raw, validated Tesla speed-wheel frame as a template.
    # The automatic set-speed controller changes only the wheel tick bits;
    # all OEM-reserved bits and the original mux value are preserved.
    if Bus.adas in can_parsers:
      speed_button_state = can_parsers[Bus.adas].message_states.get(0x3C2)
      if speed_button_state is not None and speed_button_state.update_count > self._tesla_speed_button_last_update_count:
        self._tesla_speed_button_last_update_count = speed_button_state.update_count
        if speed_button_state.last_dat:
          self.update_speed_button_template(speed_button_state.last_dat, time.monotonic_ns())

    CarStateExt.update(self, ret, ret_sp, can_parsers)
    # An AP hybrid session deliberately leaves Tesla AP active while SP may own
    # longitudinal control. Clear this at the source to avoid a
    # carState/carStateSP publication race.
    if suppress_invalid_lkas or self._ap_hybrid_lkas_suppressed(autopilot_state):
      ret.invalidLkasSetting = False

    # Keep both OP axes locked out after stock AP exits. A deliberate single
    # DOWN pull above is required before OP may resume.
    if self.ap_stalk_lockout:
      ret.cruiseState.enabled = False
      ret.invalidLkasSetting = True

    # Fail closed during the handoff window: OP longitudinal is disabled by
    # cruiseState and OP lateral by invalidLkasSetting. AP-active states are
    # deliberately excluded so the next integration stage can detect takeover.
    if stalk_handoff_block_op and not stock_ap_active:
      ret.cruiseState.enabled = False
      ret.invalidLkasSetting = True

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return {
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party),
      Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.autopilot_party),
      **CarStateExt.get_parser(CP, CP_SP),
    }
