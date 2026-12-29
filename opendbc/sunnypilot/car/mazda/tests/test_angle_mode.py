"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

How each angle EPS is set up: V6 (KSD5+3210X+D+00) by angle, or by torque as the stock unit
with the "steer by angle" switch off, the firmware before it (KSD5+3210X+C+00) as the stock torque EPS it
was built from, whatever the "steer by angle" switch says.
"""
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import get_car
from opendbc.car.mazda import angle
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, MazdaFlags, MazdaSafetyFlags
from opendbc.sunnypilot.car.mazda.angle_mode import ANGLE_MODE_PARAM, angle_eps_fitted, angle_eps_outdated, steers_by_torque

OLD_ANGLE_FW = b'KSD5+3210X+C+00' + b'\x00' * 9
STOCK_FW = b'KSD5-3210X-C-00' + b'\x00' * 9
V6_FW = b'KSD5+3210X+D+00' + b'\x00' * 9
UNKNOWN_FW = b'KSD5+3210X+Z+00' + b'\x00' * 9
ENGINE_FW = b'PX2G-188K2-H\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00'
FINGERPRINT = {0: {0x477: 8}, 1: {}, 2: {}}
# the switch as card passes it (Params.get gives a bool), as a string, absent, and with no params at all
SWITCH_ON = [[{ANGLE_MODE_PARAM: "1"}], [{ANGLE_MODE_PARAM: True}], [{"MazdaTjaButton": "0"}], [], None]
SWITCH_OFF = [[{ANGLE_MODE_PARAM: "0"}], [{ANGLE_MODE_PARAM: "False"}], [{ANGLE_MODE_PARAM: False}]]


def _fw(version, ecu="eps", address=0x730):
  return structs.CarParams.CarFw(ecu=ecu, fwVersion=version, address=address, brand="mazda")


def _car_fw(eps):
  return [_fw(eps), _fw(ENGINE_FW, "engine", 0x7e0)]


def _car(eps, params_list, platform=CAR.MAZDA_CX5_2022, alpha_long=False, reader=False):
  """The car as card sets it up. reader: every start after the first since boot fingerprints from CarParamsCache, whose carFw are capnp readers."""
  cached = structs.CarParams(carVin="JM3KF0000N0000000", carFw=_car_fw(eps))

  def get(params):
    # Use keywords: this fork keeps num_pandas in get_car (card.py passes it),
    # while upstream dropped it, so positional args would land in the wrong slot.
    return get_car(lambda wait_for_one=False: [[]], lambda msgs: None, lambda obd: None, alpha_long, False,
                   num_pandas=1, cached_params=params, fixed_fingerprint=str(platform), init_params_list_sp=params_list)
  if not reader:
    return get(cached)
  with structs.car.CarParams.from_bytes(cached.to_bytes()) as params:
    return get(params)


# ---- before V6: the stock torque EPS ----

@pytest.mark.parametrize("alpha_long", [False, True])
@pytest.mark.parametrize("platform", list(CAR))
def test_the_eps_before_v6_is_the_stock_unit(platform, alpha_long):
  # every field of the car setup, panda safety included, is the stock KSD5-3210X-C-00 unit's
  (CP, CP_SP), (stock, stock_sp) = ((p, CarInterface.get_params_sp(p, platform, FINGERPRINT, fw, alpha_long, False, False))
                                    for fw in (_car_fw(OLD_ANGLE_FW), _car_fw(STOCK_FW))
                                    for p in (CarInterface.get_params(platform, FINGERPRINT, fw, alpha_long, False, False),))
  assert CP.to_dict() == stock.to_dict() and CP_SP == stock_sp


@pytest.mark.parametrize("reader", [False, True])
@pytest.mark.parametrize("platform", [CAR.MAZDA_CX5, CAR.MAZDA_CX5_2022])
@pytest.mark.parametrize("params_list", [*SWITCH_ON, *SWITCH_OFF])
def test_the_eps_before_v6_steers_by_torque_whatever_the_switch_says(params_list, platform, reader):
  # a car that updates openpilot first keeps steering
  CI, stock = _car(OLD_ANGLE_FW, params_list, platform, reader=reader), _car(STOCK_FW, params_list, platform, reader=reader)
  CP = CI.CP
  assert CP.steerControlType == structs.CarParams.SteerControlType.torque and not CP.dashcamOnly
  assert not CP.flags & MazdaFlags.ANGLE_EPS and not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE
  assert CI.CP_SP == stock.CP_SP
  # carFw keeps what the EPS reported, for the alert and the updater; nothing else tells the two cars apart
  assert [fw.fwVersion for fw in CP.carFw] == [OLD_ANGLE_FW, ENGINE_FW]
  a, b = CP.to_dict(), stock.CP.to_dict()
  assert a.pop("carFw") != b.pop("carFw") and a == b
  assert angle_eps_outdated(CP) and not angle_eps_outdated(stock.CP)


@pytest.mark.parametrize("eps,fitted,outdated", [(V6_FW, True, False), (OLD_ANGLE_FW, False, True), (STOCK_FW, False, False), (UNKNOWN_FW, False, False)])
def test_which_eps_is_fitted(eps, fitted, outdated):
  CP = structs.CarParams(brand="mazda", carFw=_car_fw(eps))
  for reader in (False, True):
    if reader:
      with structs.car.CarParams.from_bytes(CP.to_bytes()) as r:
        assert (angle_eps_fitted(r), angle_eps_outdated(r)) == (fitted, outdated)
    assert (angle_eps_fitted(CP), angle_eps_outdated(CP)) == (fitted, outdated)


def test_which_eps_is_fitted_needs_a_mazda_eps():
  for fw in (V6_FW, OLD_ANGLE_FW):
    for CP in (None, structs.CarParams(), structs.CarParams(brand="toyota", carFw=_car_fw(fw)),
               structs.CarParams(brand="mazda", carFw=[_fw(fw, "engine", 0x7e0)])):
      assert not angle_eps_fitted(CP) and not angle_eps_outdated(CP)


# ---- V6: by angle, or by torque as the stock unit with the switch off ----

@pytest.mark.parametrize("reader", [False, True])
@pytest.mark.parametrize("platform", list(CAR))
@pytest.mark.parametrize("params_list", SWITCH_ON)
def test_v6_steers_by_angle_by_default(platform, params_list, reader):
  CP = _car(V6_FW, params_list, platform, reader=reader).CP
  assert CP.flags & MazdaFlags.ANGLE_EPS and not CP.dashcamOnly
  assert CP.steerControlType == structs.CarParams.SteerControlType.angle
  assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE            # where the panda lets no torque request through
  assert angle_eps_fitted(CP) and not angle_eps_outdated(CP)
  # the measured delay from the start (the firmware's own number follows on carStateSP once it reports)
  assert CP.steerActuatorDelay == pytest.approx(angle.STEER_ACTUATOR_DELAY) == pytest.approx(0.18)


@pytest.mark.parametrize("reader", [False, True])
@pytest.mark.parametrize("alpha_long", [False, True])
@pytest.mark.parametrize("platform", list(CAR))
@pytest.mark.parametrize("params_list", SWITCH_OFF)
def test_v6_with_the_switch_off_is_the_stock_torque_unit(platform, params_list, alpha_long, reader):
  CI, stock = (_car(eps, params_list, platform, alpha_long, reader) for eps in (V6_FW, STOCK_FW))
  CP = CI.CP
  assert CP.steerControlType == structs.CarParams.SteerControlType.torque and not CP.dashcamOnly
  assert not CP.flags & MazdaFlags.ANGLE_EPS and not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE
  assert CI.CC.angle_sender is None and not CI.CS.angle_eps
  # every other field, the tune and the panda's limits included, is the stock KSD5-3210X-C-00 unit's; carFw keeps what the EPS reported,
  # so the switch stays on the settings screen
  assert CI.CP_SP == stock.CP_SP
  assert [fw.fwVersion for fw in CP.carFw] == [V6_FW, ENGINE_FW] and angle_eps_fitted(CP)
  a, b = CP.to_dict(), stock.CP.to_dict()
  assert a.pop("carFw") != b.pop("carFw") and a == b


@pytest.mark.parametrize("last_start", [SWITCH_ON[1], SWITCH_OFF[2]])
@pytest.mark.parametrize("value,torque", [(True, False), (None, False), (False, True)])
def test_the_torque_settings_follow_v6s_switch_not_the_last_start(last_start, value, torque):
  CP = _car(V6_FW, last_start).CP
  assert steers_by_torque(CP, {ANGLE_MODE_PARAM: value}.get) is torque


@pytest.mark.parametrize("value", [True, False, None])
def test_the_switch_changes_no_other_car(value):
  get = {ANGLE_MODE_PARAM: value}.get
  SCT = structs.CarParams.SteerControlType
  assert steers_by_torque(_car(STOCK_FW, []).CP, get) and steers_by_torque(_car(OLD_ANGLE_FW, []).CP, get)
  assert not steers_by_torque(None, get)
  for sct in (SCT.torque, SCT.angle):
    assert steers_by_torque(structs.CarParams(brand="tesla", steerControlType=sct), get) is (sct == SCT.torque)


@pytest.mark.parametrize("params_list", [*SWITCH_ON, *SWITCH_OFF])
def test_the_stock_eps_and_the_switch(params_list):
  CP = _car(STOCK_FW, params_list).CP
  assert not CP.flags & MazdaFlags.ANGLE_EPS and CP.steerControlType == structs.CarParams.SteerControlType.torque
