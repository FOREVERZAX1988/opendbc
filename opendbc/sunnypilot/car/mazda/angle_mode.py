"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections.abc import Callable

from opendbc.car import structs
from opendbc.car.mazda.values import ANGLE_EPS_FW, KSD5_STOCK_EPS_FW, V6_EPS_FW

# The driver's choice on V6: steer by angle (default) or by torque, as on stock firmware
ANGLE_MODE_PARAM = "MazdaEpsAngleMode"


def _eps_reported(CP, fw_versions) -> bool:
  return CP is not None and CP.brand == "mazda" and any(fw.ecu == "eps" and fw.fwVersion in fw_versions for fw in CP.carFw)


def angle_eps_fitted(CP) -> bool:
  """The EPS reported V6, the angle firmware openpilot steers with, so the driver can pick how it steers. carFw keeps what the EPS
  reported whichever way the car is set up."""
  return _eps_reported(CP, (V6_EPS_FW,))


def angle_eps_outdated(CP) -> bool:
  """The EPS reported the angle firmware from before V6. The car is set up as the stock torque EPS (interface.py), whatever
  ANGLE_MODE_PARAM says, until the EPS is updated to V6."""
  return _eps_reported(CP, ANGLE_EPS_FW - {V6_EPS_FW})


def _is_on(value) -> bool:
  return value is None or str(value).strip() not in ("0", "False", "false")


def angle_mode_on(params_dict: dict[str, str]) -> bool:
  return _is_on(params_dict.get(ANGLE_MODE_PARAM))


def steers_by_torque(CP, get: Callable[[str], object]) -> bool:
  """Whether this car steers by torque at its next start, for the settings screens and sunnylink: from a CarParams of any earlier start
  and the angle mode switch as it stands now, so the torque settings open with the switch. `get` reads a setting."""
  if angle_eps_fitted(CP):
    return not _is_on(get(ANGLE_MODE_PARAM))
  return CP is not None and CP.steerControlType == structs.CarParams.SteerControlType.torque


def car_fw_for_params(car_fw: list[structs.CarParams.CarFw], params_dict: dict[str, str]) -> list[structs.CarParams.CarFw]:
  """The firmware list the car setup is built from. With angle mode off, V6 is set up as the stock image it was built from: a 0x243
  without its marker puts it in stock mode, where it holds the request to the stock limit table (eps-cfw camera_v6). So torque control, its
  tune and its panda limits are the stock unit's. CarParams.carFw keeps what the EPS reported."""
  if angle_mode_on(params_dict):
    return car_fw
  out = []
  for fw in car_fw:
    if fw.ecu == "eps" and fw.fwVersion == V6_EPS_FW:
      # card's cached CarParams (every start after the first since boot) hands in readers, which have no copy()
      fw = fw.as_builder() if hasattr(fw, "as_builder") else fw.copy()
      fw.fwVersion = KSD5_STOCK_EPS_FW
    out.append(fw)
  return out
