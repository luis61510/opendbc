import unittest

from opendbc.car.tesla.carstate import forward_collision_warning_active


class TestTeslaForwardCollisionWarning(unittest.TestCase):
  def test_warning_state_is_active(self):
    self.assertTrue(forward_collision_warning_active(1))

  def test_none_is_inactive(self):
    self.assertFalse(forward_collision_warning_active(0))

  def test_other_and_invalid_states_are_inactive(self):
    self.assertFalse(forward_collision_warning_active(2))
    self.assertFalse(forward_collision_warning_active(3))


if __name__ == "__main__":
  unittest.main()
