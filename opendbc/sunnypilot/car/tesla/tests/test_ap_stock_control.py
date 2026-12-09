from opendbc.car import structs
from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt, TeslaLongitudinalSource
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


def make_ap_state():
  cp = structs.CarParams()
  cp_sp = structs.CarParamsSP()
  state = CarStateExt(cp, cp_sp)
  state._ap_hybrid_enabled = True
  state._ap_dynamic_long_enabled = True
  state._dyn_high = 80
  state._dyn_low = 70
  state.das_control = {"DAS_controlCounter": 0}
  state.das_steering_control = {"DAS_steeringControlType": 1}
  state._log_dynamic_state = lambda *args, **kwargs: None

  ret = structs.CarState()
  ret.cruiseState.enabled = True
  ret.accFaulted = False
  ret.brakePressed = False
  ret.gasPressed = False
  ret.leftBlinker = False
  ret.rightBlinker = False
  ret.steeringTorque = 0.0
  return state, ret


def test_ap_session_takes_both_oem_axes_even_when_op_lateral_not_ready():
  state, ret = make_ap_state()

  active = state._update_ap_hybrid(ret, autopilot_state=3, speed_kph=40.0,
                                   status_counter=1, lateral_control_ready=False)

  assert active
  assert state._get_longitudinal_source() == TeslaLongitudinalSource.apHybridStock
  assert state.tesla_stock_longitudinal_active
  assert state.tesla_stock_lateral_active

  flags = state._longitudinal_source_flags()
  assert flags & TeslaFlagsSP.STOCK_LONGITUDINAL_ACTIVE
  assert flags & TeslaFlagsSP.AP_HYBRID_STOCK_LATERAL_ACTIVE


def test_ap_session_keeps_both_oem_axes_across_dynamic_speed_thresholds():
  state, ret = make_ap_state()

  state._update_ap_hybrid(ret, autopilot_state=3, speed_kph=40.0,
                          status_counter=1, lateral_control_ready=True)
  state._update_ap_hybrid(ret, autopilot_state=3, speed_kph=120.0,
                          status_counter=2, lateral_control_ready=True)

  assert state._get_longitudinal_source() == TeslaLongitudinalSource.apHybridStock
  assert state.tesla_stock_longitudinal_active
  assert state.tesla_stock_lateral_active


def test_ap_exit_restores_previous_longitudinal_source_after_confirmation():
  state, ret = make_ap_state()
  state._ap_dynamic_long_enabled = False

  state._update_ap_hybrid(ret, autopilot_state=3, speed_kph=60.0, status_counter=1)
  assert state.tesla_stock_longitudinal_active
  assert state.tesla_stock_lateral_active

  assert state._update_ap_hybrid(ret, autopilot_state=0, speed_kph=60.0, status_counter=2)
  assert state._update_ap_hybrid(ret, autopilot_state=0, speed_kph=60.0, status_counter=3)
  assert not state._update_ap_hybrid(ret, autopilot_state=0, speed_kph=60.0, status_counter=4)

  assert not state.tesla_ap_hybrid_active
  assert not state.tesla_stock_longitudinal_active
  assert not state.tesla_stock_lateral_active
  assert state._ap_hybrid_exit_recovery_active
