import copy
import json
import os
import time
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_THRESHOLD, TeslaFlags

from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt

ButtonType = structs.CarState.ButtonEvent.Type

# Scheme A OP/EAP coexistence timings
CRUISE_ENGAGE_DEBOUNCE_S = 0.40  # Wait after single-pull TACC so a quick 2nd pull (~0.21-0.26s) goes straight to stock EAP
DOUBLE_PULL_WINDOW_S = 0.60      # Max interval between two right-stalk down-pulls
EAP_HANDOFF_COOLDOWN_S = 2.5     # Cooldown after OP->EAP release so stock apState recovers (~1s) and user can double-pull EAP
EAP_EXIT_TACC_DEBOUNCE_S = 0.12  # Confirm EAP exited by steering override (not 1-frame glitch) before canceling lingering TACC
EAP_EXIT_TACC_MAX_S = 1.0        # Safety cap on TACC cancel after steering out of stock EAP


class CarState(CarStateBase, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self.can_define = CANDefine(DBC[CP.carFingerprint][Bus.party])
    self.shifter_values = self.can_define.dv["DI_systemStatus"]["DI_gear"]

    self.autopark = False
    self.autopark_prev = False
    self.cruise_enabled_prev = False

    self.hands_on_level = 0
    self.das_control = None
    self.stock_steer_counter = 0
    self.stock_eac_counter = 0

    # Scheme A coexistence state
    self.coexist = os.path.exists("/data/tesla_coexist")
    self.op_cruise_latched = False
    self.cruise_debounce_start: float | None = None
    self.stock_eap_latched = False
    self.stock_eap_was_eap = False
    self.eap_exit_tacc_start: float | None = None
    self.eap_exit_cancel_tacc = False
    self.stock_acc_off = False
    self.stalk_down_prev = False
    self.stalk_up_prev = False
    self.stalk_up_mads_exit = False
    self.last_stalk_down_ts = -10.0
    self.eap_handoff_until = -10.0
    self.eap_handoff_disengaging = False
    self.tlssc_last_write = -1.0
    self.tlssc_last_payload = None

  def update_autopark_state(self, autopark_state: str, cruise_enabled: bool):
    autopark_now = autopark_state in ("STARTED", "ACTIVE", "COMPLETE", "PAUSED", "RESUMED", "SELFPARK_STARTED")
    if autopark_now and not self.autopark_prev and not self.cruise_enabled_prev:
      self.autopark = True
    if not autopark_now:
      self.autopark = False
    self.autopark_prev = autopark_now
    self.cruise_enabled_prev = cruise_enabled

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # Vehicle speed
    ret.vEgoRaw = cp_party.vl["DI_speed"]["DI_vehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # Gas pedal
    ret.gasPressed = cp_party.vl["DI_systemStatus"]["DI_accelPedalPos"] > 0

    # Brake pedal
    ret.brakePressed = cp_party.vl["ESP_status"]["ESP_driverBrakeApply"] == 2

    # Steering wheel
    epas_status = cp_party.vl["EPAS3S_sysStatus"]
    self.hands_on_level = epas_status["EPAS3S_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS3S_internalSAS"]
    ret.steeringRateDeg = -cp_ap_party.vl["SCCM_steeringAngleSensor"]["SCCM_steeringAngleSpeed"]
    ret.steeringTorque = -epas_status["EPAS3S_torsionBarTorque"]

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacStatus"].get(int(epas_status["EPAS3S_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    ret.steerFaultTemporary = eac_status == "EAC_INHIBITED"

    # FSD disengages using union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    eac_error_code = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacErrorCode"].get(int(epas_status["EPAS3S_eacErrorCode"]), None)
    ret.steeringDisengage = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")

    # Cruise state
    cruise_state = self.can_define.dv["DI_state"]["DI_cruiseState"].get(int(cp_party.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)

    autopark_state = self.can_define.dv["DI_state"]["DI_autoparkState"].get(int(cp_party.vl["DI_state"]["DI_autoparkState"]), None)
    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")
    self.update_autopark_state(autopark_state, cruise_enabled)

    # Stock EAP / LKAS / Autopark detection (read before computing cruiseState.enabled for Scheme A)
    lkas_type = int(cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"])
    das_ap_state = self.can_define.dv["DAS_status"]["DAS_autopilotState"].get(int(cp_ap_party.vl["DAS_status"]["DAS_autopilotState"]), None)
    stock_ap_active = das_ap_state in ("ACTIVE_NOMINAL", "ACTIVE_RESTRICTED", "ACTIVE_NAV", "ACTIVE_FSD", "ABORTING")
    ret.stockLkas = (lkas_type != 0 or stock_ap_active) if self.coexist else (lkas_type == 2)

    # Latest stock counters and ACC state on bus 2 for zero-jump handoff & standstill standby in CarController
    self.stock_steer_counter = int(cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlCounter"])
    self.stock_eac_counter = int(cp_ap_party.vl["APS_eacMonitor"]["APS_eacMonitorCounter"])
    self.stock_acc_off = int(cp_ap_party.vl["DAS_control"]["DAS_accState"]) == 0

    if self.coexist:
      now = time.monotonic()
      veh = can_parsers.get(Bus.adas)
      stalk_status = int(veh.vl["SCCM_rightStalk"]["SCCM_rightStalkStatus"]) if (veh is not None and veh.can_valid) else 0
      stalk_down = stalk_status in (3, 4)  # DOWN_1 or DOWN_2
      stalk_down_rising = stalk_down and not self.stalk_down_prev
      self.stalk_down_prev = stalk_down

      stock_active = self.autopark or ret.stockLkas
      eac_status_raw = int(epas_status["EPAS3S_eacStatus"])
      op_steering_active = (eac_status_raw in (2, 4, 5)) and not stock_active

      if stalk_down_rising:
        is_double_pull = (now - self.last_stalk_down_ts) <= DOUBLE_PULL_WINDOW_S
        self.last_stalk_down_ts = now

        if is_double_pull and (self.op_cruise_latched or op_steering_active):
          # User double-pulled right stalk while OP/MADS is active -> cleanly release OP + MADS to stock passthrough for EAP
          self.eap_handoff_until = now + EAP_HANDOFF_COOLDOWN_S
          self.eap_handoff_disengaging = True
          self.cruise_debounce_start = None
        elif is_double_pull and self.cruise_debounce_start is not None:
          # 2nd pull arrived during single-pull debounce -> hold off OP so Tesla AP engages EAP cleanly
          self.cruise_debounce_start = now
        elif self.stock_eap_latched and not stock_active and cruise_enabled:
          # After wheel-nudge EAP exit (TACC stayed on), an explicit pull down lets OP enter via debounce
          self.stock_eap_latched = False
          self.cruise_debounce_start = now

      # Complete OP->EAP disengage once both DI cruise and EPAS steering are released (or after 0.5s cap)
      if self.eap_handoff_disengaging:
        if (not cruise_enabled and not op_steering_active) or (now >= self.eap_handoff_until - (EAP_HANDOFF_COOLDOWN_S - 0.5)):
          self.eap_handoff_disengaging = False
          self.op_cruise_latched = False

      if stock_active:
        self.stock_eap_latched = True
        self.stock_eap_was_eap = ret.stockLkas and not self.autopark
        self.eap_exit_tacc_start = None
        self.eap_exit_cancel_tacc = False
        self.op_cruise_latched = False
        self.cruise_debounce_start = None
        self.eap_handoff_disengaging = False
        ret.cruiseState.enabled = False
      elif self.eap_handoff_disengaging:
        # Keep cruiseState.enabled matching DI briefly so controlsd emits CC.cruiseControl.cancel=True once
        self.eap_exit_cancel_tacc = False
        ret.cruiseState.enabled = cruise_enabled
      elif not cruise_enabled:
        self.stock_eap_latched = False
        self.stock_eap_was_eap = False
        self.eap_exit_tacc_start = None
        self.eap_exit_cancel_tacc = False
        self.op_cruise_latched = False
        self.cruise_debounce_start = None
        ret.cruiseState.enabled = False
      elif now < self.eap_handoff_until:
        # Cooldown after OP->EAP release: stay silent in STOCK_OWNED so user can double-pull EAP as soon as apState=2
        self.eap_exit_cancel_tacc = False
        ret.cruiseState.enabled = False
      elif self.stock_eap_latched:
        # Driver steered out of stock EAP while Tesla left TACC running -> cancel lingering TACC instead of staying in TACC
        if self.stock_eap_was_eap:
          if self.eap_exit_tacc_start is None:
            self.eap_exit_tacc_start = now
          elapsed = now - self.eap_exit_tacc_start
          self.eap_exit_cancel_tacc = (EAP_EXIT_TACC_DEBOUNCE_S <= elapsed <= EAP_EXIT_TACC_MAX_S)
        else:
          self.eap_exit_cancel_tacc = False
        ret.cruiseState.enabled = False
      elif self.op_cruise_latched:
        self.eap_exit_cancel_tacc = False
        ret.cruiseState.enabled = True
      else:
        self.eap_exit_cancel_tacc = False
        if self.stock_acc_off and das_ap_state != "AVAILABLE":
          # Standstill / <30 kph where stock EAP is unavailable -> engage OP immediately with 0ms debounce
          self.op_cruise_latched = True
          self.cruise_debounce_start = None
          ret.cruiseState.enabled = True
        else:
          if self.cruise_debounce_start is None:
            self.cruise_debounce_start = now
          if (now - self.cruise_debounce_start) >= CRUISE_ENGAGE_DEBOUNCE_S:
            self.op_cruise_latched = True
            self.cruise_debounce_start = None
            ret.cruiseState.enabled = True
          else:
            ret.cruiseState.enabled = False
    else:
      # Match panda safety cruise engaged logic
      ret.cruiseState.enabled = cruise_enabled and not self.autopark

    if speed_units == "KPH":
      ret.cruiseState.speed = max(cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS, 1e-3)
    elif speed_units == "MPH":
      ret.cruiseState.speed = max(cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS, 1e-3)
    # Keep cruiseState.available True through Scheme A single-pull debounce so vCruise never flashes to V_CRUISE_UNSET (255)
    ret.cruiseState.available = cruise_state == "STANDBY" or ret.cruiseState.enabled or (self.coexist and self.cruise_debounce_start is not None)
    ret.cruiseState.standstill = False  # This needs to be false, since we can resume from stop without sending anything special
    ret.standstill = cp_party.vl["ESP_B"]["ESP_vehicleStandstillSts"] == 1
    ret.accFaulted = cruise_state == "FAULT"

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_define.dv["DI_systemStatus"]["DI_gear"].get(int(cp_party.vl["DI_systemStatus"]["DI_gear"]), "DI_GEAR_INVALID")]

    # Doors
    ret.doorOpen = cp_party.vl["UI_warning"]["anyDoorOpen"] == 1

    # Blinkers
    ret.leftBlinker = cp_party.vl["UI_warning"]["leftBlinkerBlinking"] in (1, 2)
    ret.rightBlinker = cp_party.vl["UI_warning"]["rightBlinkerBlinking"] in (1, 2)

    # Seatbelt
    ret.seatbeltUnlatched = cp_party.vl["UI_warning"]["buckleStatus"] != 1

    # Blindspot + side collision warning (exclude 3=SNA; do NOT use DAS_sideCollisionAvoid which is 2=standby on 2023 HW3)
    das_status = cp_ap_party.vl["DAS_status"]
    side_warn = int(das_status["DAS_sideCollisionWarning"])
    ret.leftBlindspot = (int(das_status["DAS_blindSpotRearLeft"]) in (1, 2)) or (side_warn in (1, 3))
    ret.rightBlindspot = (int(das_status["DAS_blindSpotRearRight"]) in (1, 2)) or (side_warn in (2, 3))
    ret.stockFcw = int(das_status["DAS_forwardCollisionWarning"]) == 1

    # AEB
    ret.stockAeb = cp_ap_party.vl["DAS_control"]["DAS_aebEvent"] == 1

    # Stock Autosteer should be off (includes FSD) unless coexist mode is enabled
    # TODO: find for TESLA_MODEL_X and HW2.5 vehicles
    if self.coexist:
      # In coexist mode, Autosteer UI setting stays ON for EAP; only disable OP when stock takes over or user triggers OP->EAP handoff
      ret.invalidLkasSetting = ret.stockLkas or self.eap_handoff_disengaging
    elif not (self.CP.flags & TeslaFlags.MISSING_DAS_SETTINGS):
      ret.invalidLkasSetting = cp_ap_party.vl["DAS_settings"]["DAS_autosteerEnabled"] != 0

    # Buttons # ToDo: add Gap adjust button

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_party.vl["DAS_control"])

    CarStateExt.update(self, ret, ret_sp, can_parsers)

    # Pushing right stalk UP (UP_1/UP_2) exits MADS lateral immediately via ButtonType.lkas
    # in both 全控 (alongside DI cruise cancel) and 混控 (pure MADS).
    # Never emits on stalk-up when OP steering is inactive, so stalk-up can never accidentally turn MADS ON.
    if self.coexist:
      _stalk_up = stalk_status in (1, 2)
      _stalk_up_events = []
      if _stalk_up and not self.stalk_up_prev and op_steering_active and not stock_active:
        self.stalk_up_mads_exit = True
        _stalk_up_events.append(structs.CarState.ButtonEvent(pressed=True, type=ButtonType.lkas))
      elif not _stalk_up and self.stalk_up_mads_exit:
        self.stalk_up_mads_exit = False
        _stalk_up_events.append(structs.CarState.ButtonEvent(pressed=False, type=ButtonType.lkas))
      self.stalk_up_prev = _stalk_up
      if _stalk_up_events:
        ret.buttonEvents = [*ret.buttonEvents, *_stalk_up_events]

    # Publish live Tesla 0x25D TLSSC + 0x238 road environment state to /dev/shm at 20Hz for longitudinal_planner
    now_tlssc = time.monotonic()
    if now_tlssc - self.tlssc_last_write >= 0.05:
      self.tlssc_last_write = now_tlssc
      try:
        das_road = cp_ap_party.vl["DAS_road"]
        veh = can_parsers.get(Bus.adas)
        if veh is not None:
          map_data = veh.vl["UI_driverAssistMapData"]
          map_ts = veh.ts_nanos["UI_driverAssistMapData"]["UI_controlledAccess"] * 1e-9
          ctrl_access = int(map_data["UI_controlledAccess"])
          road_class = int(map_data["UI_roadClass"])
        else:
          map_ts = 0.0
          ctrl_access = 0
          road_class = 0
        payload = {
          "ts": cp_ap_party.ts_nanos["DAS_road"]["DAS_stopLineDist"] * 1e-9,
          "map_ts": map_ts,
          "sm": int(das_road["DAS_tcStateMachine"]),
          "ctype": int(das_road["DAS_tcControlType"]),
          # Vehicle logs on the supported HW3 Model Y match 1 m/count, while the DBC decodes 0.5 m/count.
          "dist": das_road["DAS_stopLineDist"] * 2.0,
          "light": int(das_road["DAS_trafficLightColor"]),
          "vL": int(das_road["DAS_tcVisionLight"]),
          "vLn": int(das_road["DAS_tcVisionLine"]),
          "ctrl_access": ctrl_access,
          "road_class": road_class,
          "fused_lim_kph": float(ret_sp.speedLimit * CV.MS_TO_KPH),
        }
        if payload != self.tlssc_last_payload:
          self.tlssc_last_payload = payload
          tmp_path = "/dev/shm/tesla_tlssc.json.tmp"
          with open(tmp_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, separators=(",", ":"))
          os.replace(tmp_path, "/dev/shm/tesla_tlssc.json")
      except Exception:
        pass

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return {
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party),
      # TLSSC can be absent on this bus. Track its timestamp from the first frame without making it required.
      Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], [("DAS_road", float("nan"))], CANBUS.autopilot_party),
      **CarStateExt.get_parser(CP, CP_SP),
    }
