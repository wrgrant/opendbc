#!/usr/bin/env python3
"""Compiled Panda C safety tests for Honda Nidec v9 dedicated 0xE6 EPS-side angle control."""
import struct
import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import make_msg
from opendbc.sunnypilot.car.honda.values_ext import HondaSafetyFlagsSP

HONDA_PARAM_SP_EPS_ANGLE = HondaSafetyFlagsSP.EPS_ANGLE


def _honda_cksum(addr: int, data4: bytes, cnt: int) -> int:
  s = 0
  a = addr
  while a > 0:
    s += a & 0xF
    a >>= 4
  for b in data4:
    s += (b & 0xF) + (b >> 4)
  s += cnt & 0x3
  return (8 - s) & 0xF


def _e6_msg(angle_deg: float, req: bool, cnt: int = 0, bad_cksum: bool = False) -> object:
  q3 = max(-32768, min(32767, int(round(angle_deg * 8.0))))
  b01 = struct.pack('>h', q3)
  b2 = 0x80 if req else 0x00
  b3 = 0x00
  ck = _honda_cksum(0xE6, b01 + bytes((b2, b3)), cnt)
  if bad_cksum:
    ck ^= 0x3
  b4 = ((cnt & 0x3) << 4) | ck
  return make_msg(0, 0xE6, dat=b01 + bytes((b2, b3, b4)))


def _e4_msg(torque: int, req: bool, b3: int = 0x00, cnt: int = 0) -> object:
  b01 = struct.pack('>h', torque)
  b2 = 0x80 if req else 0x00
  ck = _honda_cksum(0xE4, b01 + bytes((b2, b3)), cnt)
  b4 = ((cnt & 0x3) << 4) | ck
  return make_msg(0, 0xE4, dat=b01 + bytes((b2, b3, b4)))


def _rx_158(speed_ms: float, cnt: int = 0) -> object:
  raw = int(round(max(0.0, speed_ms) * 3.6 / 0.01))
  b = struct.pack('>H', raw) + b'\x00' * 5
  ck = _honda_cksum(0x158, b, cnt)
  return make_msg(0, 0x158, dat=b + bytes((((cnt & 3) << 4) | ck,)))


def _rx_156(angle_deg: float, cnt: int = 0) -> object:
  raw = int(round(angle_deg * 10.0))
  b = struct.pack('>h', raw) + b'\x00\x00\x00'
  ck = _honda_cksum(0x156, b, cnt)
  return make_msg(0, 0x156, dat=b + bytes((((cnt & 3) << 4) | ck,)))


class TestHondaNidecEpsAngleSafety(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(HONDA_PARAM_SP_EPS_ANGLE)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hondaNidec, 0)
    self.safety.init_tests()

  def _seed_speed_and_angle(self, speed_ms: float, angle_deg: float):
    for i in range(6):
      self.safety.safety_rx_hook(_rx_158(speed_ms, i & 3))
      self.safety.safety_rx_hook(_rx_156(angle_deg, i & 3))

  def test_legacy_mode_blocks_0xe6(self):
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hondaNidec, 0)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(0.0, False, 0)))
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(10.0, True, 1)))
    self.assertTrue(self.safety.safety_tx_hook(_e4_msg(500, True, 0x00, 1)))

  def test_0xe4_mutual_exclusion_with_angle_bit2(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.safety.safety_tx_hook(_e4_msg(0, True, 0xC6, 0)))
    self.assertFalse(self.safety.safety_tx_hook(_e4_msg(10, True, 0xC6, 1)))
    self.assertFalse(self.safety.safety_tx_hook(_e4_msg(-500, True, 0xC6, 2)))
    self.assertTrue(self.safety.safety_tx_hook(_e4_msg(500, True, 0x82, 3)))

  def test_bus2_forwarding_blocked_and_checksum_counter_validated(self):
    self._seed_speed_and_angle(10.0, 0.0)
    self.safety.set_controls_allowed(True)
    # OpenAI P1 #2: bus 2 -> bus 0 forwarding of 0xE6 MUST be blocked!
    self.assertTrue(self.safety.safety_fwd_hook(2, 0xE6))
    # Corrupt checksum MUST be rejected!
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(0.0, True, 0, bad_cksum=True)))
    # Valid frame cnt=0 accepted; repeated cnt=0 rejected!
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(0.0, True, 0)))
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(0.5, True, 0)))
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(0.5, True, 1)))

  def test_unconditional_disarm_and_1deg_sas_lag_handoff(self):
    # OpenAI P1 #3: even when openpilot's SAS is 1 deg ahead of Panda's angle_meas,
    # both steering_pressed disarm (ANGLE_REQ=0) AND clean re-engagement MUST succeed!
    self._seed_speed_and_angle(10.0, 20.0)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(20.0, True, 0)))
    # Unconditional disarm allowed even 1 deg away from Panda SAS!
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(21.0, False, 1)))
    # Re-engage with 1 deg SAS lag (within ±2.5 deg re-entry tolerance) ALLOWED!
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(21.0, True, 2)))
    # Re-engage 10 deg away from Panda SAS BLOCKED!
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(21.0, False, 3)))
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(30.0, True, 0)))

  def test_active_speed_dependent_angle_ceiling_and_error_bound(self):
    # OpenAI P1b #1: 45.0 deg ceiling takes effect right at measured 35.0 m/s with legal 0.3 deg slew steps!
    self._seed_speed_and_angle(35.0, 44.5)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(44.5, True, 0)))
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(44.8, True, 1)))
    # Legal +0.3 deg step (<= 0.4 deg slew limit) crossing 45.0 deg at 35.0 m/s MUST be BLOCKED by ceiling!
    self._seed_speed_and_angle(35.0, 45.0)
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(45.1, True, 2)))

    # Measured-angle error bound at 35.0 m/s (<= 12 deg): target >12 deg from SAS=0 MUST be blocked!
    self.setUp()
    self._seed_speed_and_angle(35.0, 0.0)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(0.0, True, 0)))
    ang = 0.0
    blocked_err = False
    for i in range(1, 50):
      self.safety.set_timer(i * 10000)
      ang += 0.35
      if not self.safety.safety_tx_hook(_e6_msg(ang, True, i & 3)):
        blocked_err = True
        break
    self.assertTrue(blocked_err and ang < 13.0, f'Highway angle-error bound did not trip at 35 m/s (ang={ang})!')

  def test_speed_dependent_rate_limits_and_rt_disarm_and_history(self):
    self._seed_speed_and_angle(3.0, 0.0)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(0.0, True, 0)))
    self.assertTrue(self.safety.safety_tx_hook(_e6_msg(2.5, True, 1)))
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(8.0, True, 2)))  # +5.5 deg jump blocked!

    # OpenAI P1b #2: exhaust active RT frequency budget, verify:
    #   (a) further active requests are blocked AND do NOT mutate desired_angle_last!
    #   (b) valid ANGLE_REQ=0 disarm STILL SUCCEEDS even while RT budget is exhausted!
    self.setUp()
    self._seed_speed_and_angle(10.0, 0.0)
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(0)
    blocked_at = None
    last_good_cnt = 0
    for i in range(45):
      if not self.safety.safety_tx_hook(_e6_msg(0.0, True, i & 3)):
        blocked_at = i
        break
      last_good_cnt = i & 3
    self.assertIsNotNone(blocked_at, "RT frequency flood on 0xE6 was not blocked!")
    # Try advancing angle to +2.0 deg while RT-blocked -> MUST fail & NOT advance desired_angle_last!
    bad_cnt = (last_good_cnt + 1) & 3
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(2.0, True, bad_cnt)))
    # Reset RT window after 300 ms (1st call resets rt_angle_msgs), then prove desired_angle_last stayed at 0.0:
    # +3.5 deg at 10 m/s (> 2.2 deg/frame from 0.0, but would have been legal 1.5 deg from 2.0!) MUST be BLOCKED!
    self.safety.set_timer(300000)
    self.safety.safety_tx_hook(_e6_msg(0.0, True, bad_cnt))  # resets RT window
    c1 = (bad_cnt + 1) & 3
    self.assertFalse(self.safety.safety_tx_hook(_e6_msg(3.5, True, c1)))
    # Re-exhaust RT budget at t=300000 and prove valid ANGLE_REQ=0 disarm STILL SUCCEEDS immediately!
    self.safety.set_timer(300000)
    c_last = c1
    for i in range(45):
      c_try = (c_last + 1) & 3
      if not self.safety.safety_tx_hook(_e6_msg(0.0, True, c_try)):
        self.assertTrue(self.safety.safety_tx_hook(_e6_msg(0.0, False, c_try)))
        break
      c_last = c_try


if __name__ == '__main__':
  unittest.main()
