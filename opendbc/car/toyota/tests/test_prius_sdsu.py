#!/usr/bin/env python3
import unittest

from opendbc.car import structs
from opendbc.car.toyota.carcontroller import get_long_tune
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, CarControllerParams, ToyotaFlags, ToyotaSafetyFlags


class TestPriusSmartDSU(unittest.TestCase):
  def _build_params(self, extra_msgs: dict[int, int] | None = None):
    fingerprint = {0: dict(extra_msgs or {}), 1: {}, 2: {}}
    car_fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.hybrid, fwVersion=b"test")]
    return CarInterface.get_params(CAR.TOYOTA_PRIUS, fingerprint, car_fw, alpha_long=False, is_release=False, docs=False)

  def test_prius_without_smart_dsu_uses_stock_long(self):
    CP = self._build_params()
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertFalse(bool(CP.flags & ToyotaFlags.SMART_DSU))
    self.assertFalse(bool(CP.flags & ToyotaFlags.STOP_AND_GO_HACK))
    self.assertTrue(bool(CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.STOCK_LONGITUDINAL))

  def test_prius_with_smart_dsu_enables_openpilot_long_and_tuning(self):
    CP = self._build_params({0x2FF: 8})
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertTrue(CP.autoResumeSng)
    self.assertTrue(bool(CP.flags & ToyotaFlags.SMART_DSU))
    self.assertTrue(bool(CP.flags & ToyotaFlags.STOP_AND_GO_HACK))
    self.assertTrue(bool(CP.flags & ToyotaFlags.RAISED_ACCEL_LIMIT))
    self.assertFalse(bool(CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.STOCK_LONGITUDINAL))
    self.assertEqual(CP.minEnableSpeed, -1.0)
    self.assertAlmostEqual(CP.stopAccel, -1.2)
    self.assertAlmostEqual(CP.longitudinalActuatorDelay, 0.05)
    self.assertAlmostEqual(CarControllerParams(CP).ACCEL_MAX, 2.0)
    long_pid = get_long_tune(CP, CarControllerParams(CP))
    self.assertEqual(long_pid._k_i, ([2., 5.], [0.5, 0.25]))


if __name__ == "__main__":
  unittest.main()
