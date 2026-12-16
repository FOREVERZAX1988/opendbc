#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.mazda.values import DBC

# Six tracks arrive on 0x361-0x366 at RADAR_HZ. 0x361-0x364 carry moving objects. 0x365 and 0x366
# carry stationary ones: RELV_OBJ is always raw 0x3FF (no value) and the range closes at
# -vEgo*cos(angle). They stay out: they almost never hold a lead the moving slots miss, and below
# 4 m/s radard's low-speed rule would stop for a stationary object in an empty lane.
RADAR_HZ = 10
RADAR_TRACK_ADDRS = list(range(0x361, 0x367))
RADAR_USABLE_ADDRS = RADAR_TRACK_ADDRS[:4]  # the moving-object slots
RADAR_TRIGGER_MSG = RADAR_TRACK_ADDRS[-1]  # 0x366, last in the burst
SENTINEL_DIST = 4095 * 0.0625   # 255.9375 m, raw 4095
SENTINEL_ANG = 2046 * 0.015625  # 31.96875 deg, raw 2046
SENTINEL_RELV = -16 * 0.0625    # -1.0 m/s, raw -16
# A slot that moves further than its own RELV explains in one frame holds another object. The swap
# count is flat from 3/1.5 m to 10/5 m and climbs below that from the lead's own jitter.
SLOT_JUMP_X = 4.0  # m
SLOT_JUMP_Y = 2.0  # m
FRAME_DT = 1 / RADAR_HZ


# Track IDs preserve the existing DBC message names for 0x361-0x366.
def _create_radar_can_parser(car_fingerprint):
  messages = [(addr, RADAR_HZ) for addr in RADAR_TRACK_ADDRS]
  return CANParser(DBC[car_fingerprint][Bus.radar], messages, 0)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.trigger_msg = RADAR_TRIGGER_MSG
    self.rcp = None if CP.radarUnavailable else _create_radar_can_parser(CP.carFingerprint)

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    for addr in RADAR_USABLE_ADDRS:
      msg = rcp.vl[addr]

      dist = msg['DIST_OBJ']
      ang = msg['ANG_OBJ']
      relv = msg['RELV_OBJ']

      # Each sentinel is individually valid, so require the complete empty-slot signature.
      slot_empty = dist == SENTINEL_DIST and ang == SENTINEL_ANG and relv == SENTINEL_RELV
      if slot_empty:
        if addr in self.pts:
          del self.pts[addr]
        continue

      azimuth = math.radians(ang)
      d_rel = math.cos(azimuth) * dist
      y_rel = -math.sin(azimuth) * dist

      # a new object in the slot gets a new track, so radard does not carry the old one's filter over
      pt = self.pts.get(addr)
      if pt is None or abs(d_rel - pt.dRel - relv * FRAME_DT) > SLOT_JUMP_X or abs(y_rel - pt.yRel) > SLOT_JUMP_Y:
        pt = self.pts[addr] = structs.RadarData.RadarPoint()
        pt.trackId = self.track_id
        self.track_id += 1

      pt.dRel = d_rel
      pt.yRel = y_rel
      pt.vRel = relv

    ret.points = list(self.pts.values())
    return ret
