"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.can import CANParser
from opendbc.car import create_button_events, structs
from opendbc.sunnypilot.mads_base import MadsCarStateBase

ButtonType = structs.CarState.ButtonEvent.Type
LKAS_BUTTON = {1: ButtonType.lkas}


class MadsCarState(MadsCarStateBase):
  """MEB: the driver assist button (SMLS_01.FAS_Taster) toggles lateral. The panda reads the same bit."""

  def update_mads(self, ret: structs.CarState, pt_cp: CANParser) -> None:
    self.prev_lkas_button = self.lkas_button
    self.lkas_button = int(pt_cp.vl["SMLS_01"]["FAS_Taster"])
    ret.buttonEvents = [*ret.buttonEvents, *create_button_events(self.lkas_button, self.prev_lkas_button, LKAS_BUTTON)]
