#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_toyota import TestToyotaSafetyTorque


class TestToyotaMadsSafety(TestToyotaSafetyTorque):
  def _acc_main_msg(self, main_on: bool):
    return self.packer.make_can_msg_safety("PCM_CRUISE_2", 0, {"MAIN_ON": int(main_on)})

  def _enable_mads(self, extra_flags: int = 0):
    self._reset_safety_hooks()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.ENABLE_MADS | extra_flags)
    self.safety.safety_heartbeat_mads(True)

  def _assert_no_redundancy_fault(self):
    self.safety.safety_tick()
    self.assertFalse(libsafety_py.libsafety.safety_redundancy_fault)

  def test_mads_disabled_by_default(self):
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._acc_main_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._torque_cmd_msg(15)))

  def test_mads_acc_main_enables_lateral_only(self):
    self._enable_mads()
    # Rising edge of ACC Main enables lateral only, not longitudinal
    self._rx(self._acc_main_msg(False))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._acc_main_msg(True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())

    # Steering torque within rate limit is allowed, longitudinal accel is still blocked
    self.assertTrue(self._tx(self._torque_cmd_msg(15)))
    self.assertFalse(self._tx(self._accel_msg(1.0)))
    self.assertTrue(self._tx(self._accel_msg(0.0)))

    # Falling edge of ACC Main immediately blocks lateral steering
    self._rx(self._acc_main_msg(False))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._torque_cmd_msg(15)))
    self.assertTrue(self._tx(self._torque_cmd_msg(0, steer_req=0)))
    self._assert_no_redundancy_fault()

  def test_mads_brake_remain_active(self):
    self._enable_mads()
    self._rx(self._speed_msg(10.0))
    self._rx(self._acc_main_msg(True))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Pressing brake disengages longitudinal controls_allowed, keeps MADS lateral active
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self._tx(self._torque_cmd_msg(15)))
    self.assertFalse(self._tx(self._accel_msg(0.5)))
    self._assert_no_redundancy_fault()

  def test_mads_brake_disengage(self):
    self._enable_mads(ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE)
    self._rx(self._acc_main_msg(True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Brake press disengages lateral and release does NOT re-enable
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._torque_cmd_msg(15)))

    self._rx(self._user_brake_msg(False))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._assert_no_redundancy_fault()

  def test_mads_brake_pause_and_resume(self):
    self._enable_mads(ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE)
    self._rx(self._acc_main_msg(True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Brake press pauses lateral
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._torque_cmd_msg(15)))

    # Releasing brake resumes lateral automatically
    self._rx(self._user_brake_msg(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self._tx(self._torque_cmd_msg(15)))

    # If ACC Main turns off while brake is held, releasing brake must NOT resume
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._acc_main_msg(False))
    self._rx(self._user_brake_msg(False))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._assert_no_redundancy_fault()

  def test_mads_heartbeat_timeout(self):
    self._enable_mads()
    self._rx(self._acc_main_msg(True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Heartbeat true keeps lateral alive
    for _ in range(5):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Heartbeat false disengages on 3rd mismatch
    self.safety.safety_heartbeat_mads(False)
    self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._torque_cmd_msg(15)))
    self._assert_no_redundancy_fault()

  def test_mads_torque_limits_enforced(self):
    self._enable_mads()
    self._rx(self._acc_main_msg(True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())

    # Rate limit up (18) must still be enforced under MADS
    self.assertFalse(self._tx(self._torque_cmd_msg(19)))
    self.assertTrue(self._tx(self._torque_cmd_msg(18)))
    # Global max torque (1500) must still be enforced under MADS
    self.safety.set_torque_meas(1500, 1500)
    self.safety.set_desired_torque_last(1500)
    self.safety.set_rt_torque_last(1500)
    self.assertFalse(self._tx(self._torque_cmd_msg(1501)))
    self._assert_no_redundancy_fault()


if __name__ == "__main__":
  unittest.main()
