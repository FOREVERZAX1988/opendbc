"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag

from opendbc.car.toyota.values import CAR


# Direct cruise-button states in CLUTCH are route-validated on these two TSS2
# platforms only. Everything else keeps the stock PCM cruise-speed path.
VIRTUAL_CRUISE_SPEED_CAR = {
  CAR.TOYOTA_COROLLA_TSS2,
  CAR.TOYOTA_PRIUS_TSS2,
}


class ToyotaFlagsSP(IntFlag):
  # Upstream bits (1-64) keep their upstream values: TSS2_SMOOTH=32 and
  # ENHANCED_BSM=64 are read by the upstream code paths.
  SMART_DSU = 1
  RADAR_CAN_FILTER = 2
  ZSS = 4
  STOCK_LONGITUDINAL = 8
  STOP_AND_GO_HACK = 16
  TSS2_SMOOTH = 32
  ENHANCED_BSM = 64

  # Fork bits live above the upstream range (1-64). They used to start at 32,
  # which collided with upstream TSS2_SMOOTH (32) and ENHANCED_BSM (64): in a
  # Python IntFlag two members with the same value are one member, so the two
  # switches could not be used independently and SP_NEED_DEBUG_BSM (set
  # unconditionally on PRIUS TSS2) would enable upstream's EBSM path on that car.
  SP_ENHANCED_BSM = 1024
  # VIRTUAL_CRUISE_SPEED_AVAILABLE=2048 is pinned by test_virtual_cruise_speed.py
  # (and must stay disjoint from SP_BRAKE_ONSET), so upstream's 2048 assignment
  # for SP_NEED_DEBUG_BSM is moved to the next free bit. All flags are consumed
  # symbolically and recomputed at runtime, so the value stays internally consistent.
  VIRTUAL_CRUISE_SPEED_AVAILABLE = 2048
  SP_AUTO_BRAKE_HOLD = 4096
  SP_BRAKE_ONSET = 8192
  TSS2_LONG_TUNING = 16384
  SP_NEED_DEBUG_BSM = 32768


# kiBP, kiV for the PCM accel PID with TSS2_SMOOTH
TSS2_SMOOTH_KI = ([0., 3., 5., 10., 25., 36.], [0.46, 0.46, 0.31, 0.22, 0.20, 0.19])


class ToyotaSafetyFlagsSP:
  DEFAULT = 0
  UNSUPPORTED_DSU = 1
  GAS_INTERCEPTOR = 2
  ENHANCED_BSM = 4
