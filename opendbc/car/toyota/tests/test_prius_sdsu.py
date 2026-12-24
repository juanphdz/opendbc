#!/usr/bin/env python3
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.toyota.carcontroller import get_long_tune
from opendbc.car.toyota.carstate import CarState
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, CarControllerParams, DBC, ToyotaFlags, ToyotaSafetyFlags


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

  def test_prius_sdsu_distance_button(self):
    CP = self._build_params({0x2FF: 8})
    CS = CarState(CP)
    parsers = CarState.get_can_parsers(CP)
    packer = CANPacker(DBC[CAR.TOYOTA_PRIUS][Bus.pt])

    # Press FD_BUTTON on SDSU (0x2FF) -> emits gapAdjustCruise pressed
    addr, dat, _ = packer.make_can_msg("SDSU", 0, {"FD_BUTTON": 1})
    parsers[Bus.pt].update([(0, [(addr, dat, 0)])])
    out = CS.update(parsers)
    self.assertTrue(any(be.type == structs.CarState.ButtonEvent.Type.gapAdjustCruise and be.pressed for be in out.buttonEvents))

    # Release FD_BUTTON -> emits gapAdjustCruise released
    addr, dat, _ = packer.make_can_msg("SDSU", 0, {"FD_BUTTON": 0})
    parsers[Bus.pt].update([(1, [(addr, dat, 0)])])
    out = CS.update(parsers)
    self.assertTrue(any(be.type == structs.CarState.ButtonEvent.Type.gapAdjustCruise and not be.pressed for be in out.buttonEvents))


if __name__ == "__main__":
  unittest.main()
