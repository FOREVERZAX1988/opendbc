"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car.mazda.values import ANGLE_EPS_FW, V6_EPS_FW, MazdaFlags

# The driver's switch for angle steering (default on). Off, V6 does not steer at all: it never steers by torque (values.V6_EPS_FW)
ANGLE_MODE_PARAM = "MazdaEpsAngleMode"


def _eps_reported(CP, fw_versions) -> bool:
  return CP is not None and CP.brand == "mazda" and any(fw.ecu == "eps" and fw.fwVersion in fw_versions for fw in CP.carFw)


def angle_eps_fitted(CP) -> bool:
  """The EPS reported V6, the angle firmware openpilot steers with."""
  return _eps_reported(CP, (V6_EPS_FW,))


def angle_eps_outdated(CP) -> bool:
  """The EPS reported the angle firmware from before V6. The car is set up as the stock torque EPS (interface.py), whatever
  ANGLE_MODE_PARAM says, until the EPS is updated to V6."""
  return _eps_reported(CP, ANGLE_EPS_FW - {V6_EPS_FW})


def angle_mode_on(params_dict: dict[str, str]) -> bool:
  return str(params_dict.get(ANGLE_MODE_PARAM, "1")).strip() not in ("0", "False", "false")


def v6_angle_mode_off(CP, params_dict: dict[str, str]) -> bool:
  """V6 in the car and "steer by angle" off: openpilot does not steer, and says what to do (car_specific.py angleEpsAngleModeOff)."""
  return bool(CP.flags & MazdaFlags.ANGLE_EPS) and not angle_mode_on(params_dict)
