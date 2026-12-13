import os
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.lateral import apply_steer_angle_limits_vm

GearShifter = structs.CarState.GearShifter
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


class CarController(CarControllerBase, CoopSteeringCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    CoopSteeringCarController.__init__(self)
    self.apply_angle_last = 0
    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

    # Scheme A atomic bus ownership tracking
    self.coexist = os.path.exists("/data/tesla_coexist")
    self.op_owned_prev = False
    self.long_standby_prev = False
    self.steer_cntr = 0
    self.eac_cntr = 0
    self.long_cntr = 0
    self.last_steer_frame = -2
    self.last_eac_frame = -10
    self.last_long_frame = -4

  def update(self, CC, CC_SP, CS, now_nanos):
    CoopSteeringCarController.update(self, self.CP_SP)
    actuators = CC.actuators
    can_sends = []

    # Tesla EPS enforces disabling steering on heavy lateral override force.
    # When enabling in a tight curve, we wait until user reduces steering force to start steering.
    # Canceling is done on rising edge and is handled generically with CC.cruiseControl.cancel
    lat_active = CC.latActive and CS.hands_on_level < 3

    if self.coexist:
      stock_in_control = CS.autopark or CS.out.stockLkas
      op_want_control = (CC.latActive or CC.longActive or CC.enabled) and not stock_in_control

      if op_want_control:
        entering_op = not self.op_owned_prev
        if entering_op:
          # Sync rolling counters to stock + 1 on STOCK_OWNED -> OP_OWNED transition for zero counter jump.
          # If already transmitting low-speed standby 0x2B9, keep long_cntr continuous with our own stream.
          self.steer_cntr = (CS.stock_steer_counter + 1) % 16
          self.eac_cntr = (CS.stock_eac_counter + 1) % 16
          if not self.long_standby_prev:
            self.long_cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
          self.apply_angle_last = CS.out.steeringAngleDeg
        self.long_standby_prev = False

        # Send 0x488 first (and always on entering_op) so panda enters OP_OWNED before 0x27D/0x2B9.
        # On entering_op, seed with current measured angle (0 deg jump, VM-clamped) and keep strict >=2-frame (50Hz) cadence.
        if entering_op or (self.frame - self.last_steer_frame >= 2):
          target_angle = CS.out.steeringAngleDeg if entering_op else actuators.steeringAngleDeg
          self.apply_angle_last = apply_steer_angle_limits_vm(target_angle, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                              lat_active, CarControllerParams, self.VM)
          can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, lat_active, self.coop_steering.control_type, self.steer_cntr))
          self.steer_cntr = (self.steer_cntr + 1) % 16
          self.last_steer_frame = self.frame

        if entering_op or (self.frame - self.last_eac_frame >= 10):
          can_sends.append(self.tesla_can.create_steering_allowed(self.eac_cntr))
          self.eac_cntr = (self.eac_cntr + 1) % 16
          self.last_eac_frame = self.frame

        if self.CP.openpilotLongitudinalControl:
          if entering_op or (self.frame - self.last_long_frame >= 4):
            state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
            accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
            can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, self.long_cntr, CS.out.vEgo, CC.longActive))
            self.long_cntr = (self.long_cntr + 1) % 8
            self.last_long_frame = self.frame
        elif CC.cruiseControl.cancel:
          cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8
          can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))
      else:
        self.apply_angle_last = CS.out.steeringAngleDeg
        if self.op_owned_prev and not stock_in_control:
          # Send one clean NONE steering frame so EPAS releases immediately and panda flips back to STOCK_OWNED
          can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, False, self.coop_steering.control_type, self.steer_cntr))
          self.steer_cntr = (self.steer_cntr + 1) % 16
          self.last_steer_frame = self.frame

        # Cancel DI cruise when OP owns the cruise session, is handing off to EAP, or driver steered out of stock EAP
        # leaving lingering TACC (never during active stock EAP/Autopark/debounce).
        sent_long_cancel = False
        if CC.cruiseControl.cancel and not stock_in_control and (self.op_owned_prev or CS.op_cruise_latched or CS.eap_handoff_disengaging):
          sent_long_cancel = True
          if self.op_owned_prev:
            if self.CP.openpilotLongitudinalControl:
              cntr = self.long_cntr
              self.long_cntr = (self.long_cntr + 1) % 8
            else:
              cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
            can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))
            self.last_long_frame = self.frame
          elif self.frame - self.last_long_frame >= 4:
            cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
            can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))
            self.last_long_frame = self.frame
        elif CS.eap_exit_cancel_tacc and not stock_in_control:
          sent_long_cancel = True
          if self.frame - self.last_long_frame >= 4:
            cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
            can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))
            self.last_long_frame = self.frame

        # Low-speed / standstill readiness: when stock DAS reports ACC_OFF (0) in Drive, send zero-actuation
        # 0x2B9 (acc=4, 0 m/s^2) so DI stays STANDBY and single-pull OP works from 0 kph without affecting EAP/Autopark.
        want_long_standby = (
          (not sent_long_cancel) and
          self.CP.openpilotLongitudinalControl and
          (not stock_in_control) and
          (not CS.out.stockAeb) and
          (not CS.eap_handoff_disengaging) and
          (not CS.eap_exit_cancel_tacc) and
          (not CS.op_cruise_latched) and
          (CS.out.gearShifter == GearShifter.drive) and
          CS.stock_acc_off
        )
        if want_long_standby:
          if not self.long_standby_prev:
            self.long_cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
          if (not self.long_standby_prev) or (self.frame - self.last_long_frame >= 4):
            can_sends.append(self.tesla_can.create_longitudinal_command(4, 0.0, self.long_cntr, CS.out.vEgo, False))
            self.long_cntr = (self.long_cntr + 1) % 8
            self.last_long_frame = self.frame
        self.long_standby_prev = want_long_standby

      self.op_owned_prev = op_want_control
    else:
      if self.frame % 2 == 0:
        # Angular rate limit based on speed
        self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                            lat_active, CarControllerParams, self.VM)

        can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, lat_active, self.coop_steering.control_type))

      if self.frame % 10 == 0:
        can_sends.append(self.tesla_can.create_steering_allowed())

      # Longitudinal control
      if self.CP.openpilotLongitudinalControl:
        if self.frame % 4 == 0:
          state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
          accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
          cntr = (self.frame // 4) % 8
          can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive))

      else:
        # Increment counter so cancel is prioritized even without openpilot longitudinal
        if CC.cruiseControl.cancel:
          cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
          can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
