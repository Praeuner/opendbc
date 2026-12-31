"""BluePilot's experimental Ford hybrid/EV deceleration controller tests."""
import unittest
from types import SimpleNamespace as NS

from opendbc.car.ford.values import CarControllerParams
from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import FORD_FLAG_BP_HEV_CLUSTER_DATA
from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import EV_DECEL_OFF, EV_DECEL_ON, EvDecelRequest, LongitudinalExt
from opendbc.sunnypilot.car.ford.bluepilot.values_bp import FordSafetyFlagsBP

INACTIVE = CarControllerParams.INACTIVE_GAS


def make(deep=False, car="FORD_MUSTANG_MACH_E_MK1", flags=FORD_FLAG_BP_HEV_CLUSTER_DATA):
  CP = NS(flags=flags, carFingerprint=car)
  CP_SP = NS(safetyParam=FordSafetyFlagsBP.REGEN_BLEND if deep else 0)
  return LongitudinalExt(CP, CP_SP)


def step(ext, accel, gas, *, regen=False, ev_decel=True, coast_allowed=False):
  cc_sp = NS(leadOne=NS(status=False, dRel=0.0, vRel=0.0, vLead=0.0),
             params=[NS(key="BPLongRegenBlend", value="1" if regen else "0"),
                     NS(key="BPLongEVDecel", value="1" if ev_decel else "0")])
  cs = NS(out=NS(vEgo=15.0, aEgo=0.0, gasPressed=False, brakePressed=False),
          bp=NS(regen_power_limit_kw=None, one_pedal_drive=True))
  return ext.update(NS(longActive=True), cc_sp, cs, accel, gas, 0.0, coast_allowed=coast_allowed)


class TestEvDecelRequest(unittest.TestCase):
  def test_decel_bit_uses_hysteresis(self):
    request = EvDecelRequest()

    def update(accel):
      return request.update(accel, coast_allowed=True, brake_request=True, long_active=True)

    self.assertFalse(update(EV_DECEL_ON + 0.01))
    self.assertTrue(update(EV_DECEL_ON - 0.01))
    self.assertTrue(update(EV_DECEL_OFF - 0.01))
    self.assertFalse(update(EV_DECEL_OFF + 0.01))

  def test_outside_coasting_follows_brake_request_and_inactive_resets(self):
    request = EvDecelRequest()
    self.assertTrue(request.update(-0.1, coast_allowed=False, brake_request=True, long_active=True))
    self.assertFalse(request.update(-1.0, coast_allowed=False, brake_request=False, long_active=True))
    self.assertFalse(request.update(-1.0, coast_allowed=True, brake_request=True, long_active=False))


class TestHybridEvDecelController(unittest.TestCase):
  def test_uses_separate_precharge_and_decel_requests(self):
    ext = make()
    _, gas, decel, precharge = step(ext, -0.3, -0.3, coast_allowed=True)
    self.assertEqual((gas, decel, precharge), (-0.3, False, True))
    _, gas, decel, precharge = step(ext, EV_DECEL_ON - 0.01, EV_DECEL_ON - 0.01, coast_allowed=True)
    self.assertEqual((gas, decel, precharge), (INACTIVE, True, True))
    _, gas, decel, precharge = step(ext, EV_DECEL_OFF + 0.01, EV_DECEL_OFF + 0.01, coast_allowed=True)
    self.assertEqual((gas, decel, precharge), (EV_DECEL_OFF + 0.01, False, True))

  def test_applies_to_hybrids_and_evs(self):
    for car in ("FORD_F_150_LIGHTNING_MK1", "FORD_MUSTANG_MACH_E_MK1", "FORD_MUSTANG_MACH_E_MK1_5",
                "FORD_F_150_MK14"):
      with self.subTest(car=car):
        ext = make(car=car)
        _, gas, decel, precharge = step(ext, -0.5, -0.5, coast_allowed=True)
        self.assertEqual((gas, decel, precharge), (INACTIVE, True, True))

  def test_requires_hybrid_or_ev_data_and_resets_when_disabled(self):
    ext = make(car="FORD_F_150_MK14", flags=0)
    _, gas, decel, precharge = step(ext, -0.1, -0.1, coast_allowed=True)
    self.assertEqual((gas, decel, precharge), (-0.1, False, False))

    ext = make()
    step(ext, -0.5, -0.5, coast_allowed=True)
    self.assertTrue(ext.ev_decel_request.active)
    step(ext, -0.5, -0.5, ev_decel=False, coast_allowed=True)
    self.assertFalse(ext.ev_decel_request.active)

  def test_keeps_stock_floor_when_coasting_is_not_allowed(self):
    ext = make(deep=True)
    _, gas, decel, precharge = step(ext, -0.8, -0.8, regen=True, coast_allowed=False)
    self.assertEqual((gas, decel, precharge), (INACTIVE, True, True))

  def test_takes_precedence_over_regen_coasting(self):
    ext = make()
    _, _, decel, precharge = step(ext, -0.4, -0.4, regen=True, coast_allowed=True)
    self.assertFalse(decel)
    self.assertTrue(precharge)
