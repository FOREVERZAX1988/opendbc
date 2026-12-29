"""Seeded random stimuli for every Mazda safety param, for the behaviour lock (lock.py runs it under tracer.py).

Asserts nothing: the trace is the result. Frames are biased to pass the checksums and counters so
the sequences reach past the validity checks.
"""
import itertools
import random

import pytest

from opendbc.car.structs import CarParams
from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_mazda import RETIRED_PCM_HOLD

# with the retired PCM_HOLD bit, which must change nothing
FLAGS = [MazdaSafetyFlags.LONG, MazdaSafetyFlags.EPS_HW, MazdaSafetyFlags.RADAR_RACE, RETIRED_PCM_HOLD,
         MazdaSafetyFlags.RACE_PROBE, MazdaSafetyFlags.ANGLE]
STEPS = 1500
ANGLE_IDENTS = [(0x16, 0x3F, 0xB6), (0x16, 0x1A, 0x15)]      # the listed angle firmware: build and CAL_ID


def crz_info_cks(d):
  s = sum(d[0:5]) + (d[5] & 0xF0) + (d[6] & 0x3F)
  return (0xFF - (s & 0xFF)) & 0xFF


def addr_cks(addr, d):
  s = (addr >> 8) + (addr & 0xFF) + sum(d[0:7])
  return (~s) & 0xFF


def steer_cks(d):
  angle = ((d[2] << 8) | d[3]) >> 1
  s = ((angle >> 8) & 0x7F) + (angle & 0xFF) + (d[5] >> 4)
  return (~s) & 0xFF


class Gen:
  def __init__(self, rng):
    self.r = rng
    self.ctr = {}

  def nxt(self, key, mod=16):
    c = (self.ctr.get(key, 0) + (1 if self.r.random() < 0.9 else self.r.randrange(mod))) % mod
    self.ctr[key] = c
    return c

  def crz_info(self):
    r = self.r
    d = [0x01, 0xFF, 0xE0 | r.randrange(4), r.randrange(256), r.randrange(256) & 0xE0, 0, 0, 0]
    if r.random() < 0.6:
      d[4] |= 0x02  # ACC_ACTIVE (bit 33)
    if r.random() < 0.1:
      d[5] |= 0x04  # STOPPING
    if r.random() < 0.1:
      d[6] |= 0x10 | (0x40 if r.random() < 0.5 else 0)
    if r.random() < 0.1:
      d[r.randrange(8)] ^= 1 << r.randrange(8)  # emergency-shaped or odd bits
    d[6] = (d[6] & 0xF0) | self.nxt(0x21b)
    d[7] = crz_info_cks(d)
    return d

  def crz_ctrl(self):
    r = self.r
    d = [r.randrange(256) for _ in range(8)]
    d[0] = (d[0] & ~0x08) | (0x08 if r.random() < 0.7 else 0)
    d[2] = (d[2] & 0x7F) | (0x80 if r.random() < 0.5 else 0)
    d[3] = (d[3] & 0x1F) | (r.randrange(8) << 5)
    return d

  def angle_fb(self):
    r = self.r
    d = [r.randrange(256) for _ in range(8)]
    d[5] = (d[5] & 0xF8) | (0x07 if r.random() < 0.8 else r.randrange(8))
    reason = 0 if r.random() < 0.9 else r.choice([10, 12, r.randrange(16)])
    ctr = 0 if r.random() < 0.05 else (self.nxt(0x219, 15) + 1)
    d[6] = (reason << 4) | ctr
    d[7] = addr_cks(0x219, d)
    return d

  def angle_status(self):
    r = self.r
    d = [r.randrange(256) for _ in range(8)]
    page = 0 if r.random() < 0.4 else r.randrange(8)
    d[0] = (5 << 4) | (0 if (page == 0 and r.random() < 0.5) else (self.nxt(0x6b3, 15) + 1))
    if r.random() < 0.05:
      d[0] = r.randrange(256)
    d[1] = (page << 5) | (d[1] & 0x1F)
    if page == 0 and r.random() < 0.9:
      d[4], d[5], d[6] = r.choice(ANGLE_IDENTS)
    d[7] = addr_cks(0x6B3, d)
    return d

  def steer(self):
    r = self.r
    d = [r.randrange(256) for _ in range(8)]
    d[3] &= 0xFE
    d[7] = d[7]
    d[4] = steer_cks(d) if r.random() < 0.9 else r.randrange(256)
    return d

  def angle_frame(self):
    # M1: CTR in byte0 high nibble, REQ 0x800, marker 5, mode 1/2, target 14 bits, checksum
    r = self.r
    ctr = r.randrange(16)
    req = 0x800
    mode = r.choice([1, 2, 2, 0, 3]) if r.random() < 0.95 else r.randrange(4)
    target = r.randrange(-60, 60) & 0x3FFF if r.random() < 0.8 else r.randrange(1 << 14)
    p8 = (5 << 8) | (mode << 6) | ((target >> 12) & 0x3)
    pa = target & 0xFFF
    d = [0] * 8
    d[0] = (ctr << 4) | (req >> 8)
    d[1] = req & 0xFF
    d[2] = 0
    d[3] = (p8 >> 6) & 0x3F
    d[4] = ((p8 & 0x3F) << 2) | ((pa >> 10) & 0x3)
    d[5] = (pa >> 2) & 0xFF
    d[6] = (pa & 0x3) << 6
    p7 = d[3] >> 6
    pc = (d[6] >> 4) & 0x3
    p13 = (d[6] >> 3) & 1
    s = d[2] + (req >> 8) + ctr + req + (((p7 & 0x3) << 4) | (p8 >> 8)) + p8 + (pa >> 6) + (((pa & 0x3F) << 2) | pc) + p13
    d[7] = (~s) & 0xFF
    if r.random() < 0.05:
      d[r.randrange(8)] ^= 1 << r.randrange(8)
    return d

  def lkas_torque(self):
    r = self.r
    t = (2048 + r.randrange(-1400, 1400)) & 0xFFF
    d = [r.randrange(256) & 0xF0 | (t >> 8), t & 0xFF, r.randrange(256), 0, 0, r.randrange(256), r.randrange(256), r.randrange(256)]
    if r.random() < 0.1:
      d[3], d[4] = r.randrange(256), r.randrange(256)
    return d

  def btns(self):
    r = self.r
    choice = r.random()
    if choice < 0.3:
      return [0x01, 0, 0, 0, 0, 0, 0, 0]
    if choice < 0.45:
      return [0x00, 0x81, 0xFE, 0xC0 | (r.randrange(16) << 2), 0, 0, 0, 0]
    d = [0] * 8
    for _ in range(r.randrange(3)):
      b = r.choice([0, 2, 4, 5, 11, 13, 15, 16, r.randrange(64)])
      d[b // 8] |= 1 << (b % 8)
    return d

  def radar_capture(self):
    caps = [(0x499, [0x00, 0x08, 0xc0, 0, 0, 0, 0, 0]), (0x499, [0x00, 0x98, 0x40, 0, 0, 0, 0, 0]),
            (0x361, [0xff, 0xf7, 0xfe, 0xfe, 0x1f, 0xc0, 0x00, 0x80]), (0x365, [0xff, 0xf7, 0xfe, 0x7f, 0xfb, 0xff, 0x3f, 0xc0])]
    addr, d = self.r.choice(caps)
    d = list(d)
    d[7] = (d[7] & 0xF0) | self.r.randrange(16)
    if self.r.random() < 0.1:
      d[self.r.randrange(8)] ^= 1 << self.r.randrange(8)
    return addr, d

  def uds(self):
    r = self.r
    return r.choice([[0x02, 0x3e, 0x80, 0, 0, 0, 0, 0], [0x02, 0x10, 0x01, 0, 0, 0, 0, 0], [0x02, 0x10, 0x02, 0, 0, 0, 0, 0],
                     [0x02, 0x10, 0x03, 0, 0, 0, 0, 0], [r.randrange(256) for _ in range(8)]])


def make(addr, bus, d):
  return libsafety_py.make_CANPacket(addr, bus, bytes(d))


def params():
  for bits in itertools.product([0, 1], repeat=len(FLAGS)):
    param = sum(f for f, b in zip(FLAGS, bits, strict=True) if b)
    for sp in (0, 1):
      yield param, sp


@pytest.mark.parametrize("param,sp", list(params()))
def test_fuzz(param, sp):
  safety = libsafety_py.libsafety
  rng = random.Random(param * 2 + sp)
  g = Gen(rng)
  safety.set_current_safety_param_sp(sp)
  safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
  safety.init_tests()
  safety.set_mads_params(rng.random() < 0.5, False, False)
  t = 0
  safety.set_timer(t)
  last_radar = make(0x21b, 0, g.crz_info())
  last_ctrl = make(0x21c, 0, g.crz_ctrl())
  for _ in range(STEPS):
    t = (t + rng.choice([0, 1000, 4000, 10000, 12000, 20000, 50000, 300000, 1200000])) & 0xFFFFFFFF
    safety.set_timer(t)
    op = rng.random()
    if op < 0.45:
      kind = rng.random()
      bus = 0 if rng.random() < 0.85 else 2
      if kind < 0.12:
        last_radar = make(0x21b, bus, g.crz_info())
        msg = last_radar
      elif kind < 0.2:
        last_ctrl = make(0x21c, bus, g.crz_ctrl())
        msg = last_ctrl
      elif kind < 0.28:
        msg = make(0x219, bus, g.angle_fb())
      elif kind < 0.33:
        msg = make(0x6B3, bus, g.angle_status())
      elif kind < 0.4:
        msg = make(0x082, bus, g.steer())
      elif kind < 0.48:
        msg = make(0x202, bus, [rng.randrange(256) for _ in range(8)])
      elif kind < 0.55:
        msg = make(0x165, bus, [rng.randrange(256) for _ in range(8)])
      elif kind < 0.62:
        msg = make(0x09d, bus, g.btns())
      elif kind < 0.68:
        msg = make(0x240, bus, [rng.randrange(256) for _ in range(8)])
      elif kind < 0.73:
        w = rng.randrange(40000, 45000)
        msg = make(0x215, bus, [w >> 8, w & 0xFF] * 4)
      elif kind < 0.8:
        msg = make(0x243, bus, g.angle_frame() if rng.random() < 0.5 else g.lkas_torque())
      else:
        msg = make(rng.choice([0x440, 0xfd, 0x499, 0x361, 0x764, 0x21e]), bus, [rng.randrange(256) for _ in range(8)])
      safety.safety_rx_hook(msg)
      safety.safety_fwd_hook(bus, msg[0].addr)
    elif op < 0.8:
      kind = rng.random()
      bus = 0 if rng.random() < 0.9 else 2
      if kind < 0.25:
        msg = make(0x243, bus, g.angle_frame() if rng.random() < 0.5 else g.lkas_torque())
      elif kind < 0.35:
        msg = make(0x440, bus, [rng.randrange(256) for _ in range(8)])
      elif kind < 0.55:
        msg = make(0x21b, bus, g.crz_info())
      elif kind < 0.65:
        msg = make(0x21c, bus, g.crz_ctrl())
      elif kind < 0.78:
        msg = make(0x09d, bus, g.btns())
      elif kind < 0.9:
        addr, d = g.radar_capture()
        msg = make(addr, bus, d)
      else:
        msg = make(0x764, bus, g.uds())
      safety.safety_tx_hook(msg)
    elif op < 0.9:
      out = libsafety_py.ffi.new('CANPacket_t *')
      op_msg = make(0x21b, 0, g.crz_info())
      safety.safety_race_build(last_radar, op_msg, rng.choice([0, 30000, 70000, 900000, 2000000]), out)
      out2 = libsafety_py.ffi.new('CANPacket_t *')
      safety.safety_shadow_build(last_ctrl, make(0x21c, 0, g.crz_ctrl()), rng.choice([0, 100000, 300000]), out2)
      safety.safety_race_slot()
      safety.safety_shadow_slot()
    elif op < 0.95:
      safety.set_controls_allowed(rng.random() < 0.7)
      if rng.random() < 0.5:
        safety.set_controls_allowed_lateral(rng.random() < 0.7)
      if rng.random() < 0.2:
        safety.set_gas_pressed_prev(rng.random() < 0.5)
    else:
      safety.safety_tick()
