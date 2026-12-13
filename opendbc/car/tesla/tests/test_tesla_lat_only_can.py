import io
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from opendbc.car import Bus, structs
from opendbc.car.tesla import carcontroller


class TestTeslaLatOnlyCAN(unittest.TestCase):
  def setUp(self):
    self.config = 0
    self.revision = 1
    self.missing = False
    self.malformed = False
    config_os = SimpleNamespace(stat=self.config_stat, path=SimpleNamespace(exists=lambda _: False))
    self.enterContext(patch.object(carcontroller, "os", config_os))
    self.enterContext(patch.object(carcontroller, "open", self.open_config, create=True))
    cp = carcontroller.get_safety_CP()
    cp.openpilotLongitudinalControl = True
    self.controller = carcontroller.CarController({Bus.party: "tesla_model3_party"}, cp, SimpleNamespace(flags=0))
    self.controller.angle_coop._refresh_mode = lambda: 0
    self.cs = SimpleNamespace(
      out=SimpleNamespace(
        cruiseState=SimpleNamespace(enabled=False), vEgo=12.0, vEgoRaw=12.0,
        steeringAngleDeg=0.0, steeringRateDeg=0.0, steeringTorque=0.0,
        leftBlinker=False, rightBlinker=False, stockLkas=False, stockAeb=False,
        gearShifter=structs.CarState.GearShifter.drive,
      ),
      hands_on_level=0, autopark=False, stock_steer_counter=0, stock_eac_counter=0,
      das_control={"DAS_controlCounter": 0}, stock_acc_off=True, op_cruise_latched=False,
      eap_handoff_disengaging=False, eap_exit_cancel_tacc=False,
    )
    self.cc = structs.CarControl.new_message()
    self.cc.latActive = True
    self.cc.longActive = True
    self.cc.enabled = True

  def config_stat(self, _):
    if self.missing:
      raise FileNotFoundError
    return SimpleNamespace(st_ino=self.revision, st_mtime_ns=0, st_ctime_ns=0, st_size=0)

  def open_config(self, path, *_args, **_kwargs):
    if path.endswith("tesla_blinker_pause_lat"):
      raise FileNotFoundError
    return io.StringIO("{" if self.malformed else json.dumps({"control_mode": self.config}))

  def set_mode(self, mode):
    self.config = mode
    self.revision += 1

  def step(self, accel, *, mads=True, cancel=False):
    self.cc.actuators.accel = accel
    self.cc.cruiseControl.cancel = cancel
    sp = None if mads is None else SimpleNamespace(mads=SimpleNamespace(available=mads))
    _, frames = self.controller.update(self.cc.as_reader(), sp, self.cs, 0)
    long_frames = []
    for addr, data, _ in frames:
      if addr == 0x2B9:
        bits = int.from_bytes(data, "little")
        long_frames.append(((bits >> 12) & 15, (bits >> 35) & 511, (bits >> 44) & 511))
    return long_frames

  def assert_neutral(self, frames):
    # DAS_accelMin/Max use 0.04 m/s² per count and a -15 m/s² offset.
    self.assertTrue(all(lo == hi == 375 for _, lo, hi in frames), frames)

  def test_without_coexist(self):
    self.set_mode(1)
    self.assertEqual(self.step(1.2), [])
    self.assertEqual(self.step(-1.2, cancel=True), [(13, 375, 375)])

  def test_hot_switch(self):
    for coexist in (True, False):
      with self.subTest(coexist=coexist):
        self.controller.coexist = coexist
        self.controller.frame = 40
        self.controller.last_long_frame = 36
        self.set_mode(0)
        self.assertTrue(any(lo != 375 for _, lo, _ in self.step(1.2)))
        self.set_mode(1)
        for _ in range(3):
          self.assert_neutral(self.step(-1.2))
        frames = self.step(-1.2)
        self.assert_neutral(frames)
        self.assertEqual(bool(frames), coexist)

  def test_mads_unavailable_or_missing(self):
    self.controller.coexist = True
    self.set_mode(1)
    for mads in (False, None):
      with self.subTest(mads=mads):
        self.controller.last_long_frame = self.controller.frame - 4
        frames = self.step(-1.2, mads=mads)
        self.assertTrue(frames)
        self.assert_neutral(frames)

  def test_legacy_default_and_config_failure_recovery(self):
    self.controller.coexist = True
    self.missing = True
    self.assertTrue(any(lo != 375 for _, lo, _ in self.step(1.2)))
    self.missing = False
    self.set_mode(1)
    self.controller.last_long_frame = self.controller.frame - 4
    self.assert_neutral(self.step(-1.2))
    self.missing = True
    self.controller.last_long_frame = self.controller.frame - 4
    self.assert_neutral(self.step(-1.2))
    self.missing = False
    self.malformed = True
    self.revision += 1
    self.controller.last_long_frame = self.controller.frame - 4
    self.assert_neutral(self.step(-1.2))
    self.malformed = False
    self.set_mode(0)
    self.controller.last_long_frame = self.controller.frame - 4
    self.assertTrue(any(lo != 375 for _, lo, _ in self.step(-1.2)))
