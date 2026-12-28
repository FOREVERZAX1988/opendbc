"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The vehicle page's rows: which a car gets, and how a value on the bus becomes a reading.
"""
import pytest

from opendbc.can import CANPacker
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR as FORD
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.mazda.values import CAR as MAZDA
from opendbc.car.mock.values import CAR as MOCK
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.values import PLATFORMS
from opendbc.car.volkswagen.values import CAR as VW
from opendbc.sunnypilot.car.vehicle_info import BROADCAST_FRESH_NANOS, ITEMS, MAIN_BUSES, Unit, VehicleInfo, get_vehicle_info_items

FRAME = 10_000_000


def params(platform):
  CI = interfaces[platform]
  CP = CI.get_non_essential_params(platform)
  return CP, CI.get_non_essential_params_sp(CP, platform)


def car(platform):
  CP, CP_SP = params(platform)
  return interfaces[platform](CP, CP_SP)


class Page:
  """A VehicleInfo and a bus to put messages on."""

  def __init__(self, platform):
    CI = car(platform)
    self.info = VehicleInfo(CI.CP, CI.CP_SP, CI.can_parsers)
    self.packer = CANPacker(self.info.cp.dbc_name)
    self.nanos = FRAME

  def send(self, msg, bus=None, **sigs):
    self.frames([self.packer.make_can_msg(msg, self.info.cp.bus if bus is None else bus, sigs)])

  def frames(self, frames):
    self.nanos += FRAME
    self.info.update([(self.nanos, frames)])

  def readings(self):
    return {key: value for key, value, valid in self.info.values() if valid}


@pytest.mark.parametrize("platform", list(PLATFORMS))
def test_every_car_gets_a_page(platform):
  CI = car(platform)
  items = get_vehicle_info_items(CI.CP, CI.CP_SP)
  assert len({item.key for item in items}) == len(items)
  assert len({item.label for item in items}) == len(items), "two tiles would read the same"
  if any(item.signals for item in items):
    # the page's rows come from the platform's DBC table, the reader's from the car's own parser: they must agree
    main = next(CI.can_parsers[bus] for bus in MAIN_BUSES if bus in CI.can_parsers)
    assert main.dbc_name in PLATFORMS[platform].config.dbc_dict.values()
  info = VehicleInfo(CI.CP, CI.CP_SP, CI.can_parsers)
  info.update([(FRAME, [])])
  assert info.values() == [(item.key, 0.0, False) for item in items], "a row nothing was heard for has no reading"


def test_every_listed_signal_is_some_cars():
  listed = {signal for item in ITEMS for signal in item.signals}
  bound = {signal for platform in PLATFORMS for item in get_vehicle_info_items(*params(platform)) for signal in item.signals}
  assert listed == bound


def test_a_car_without_a_dbc_has_no_rows():
  CP, CP_SP = params(MOCK.MOCK)
  assert get_vehicle_info_items(CP, CP_SP) == []


def test_only_mazda_has_a_recommended_pressure():
  for platform in PLATFORMS:
    CP, CP_SP = params(platform)
    for item in get_vehicle_info_items(CP, CP_SP):
      expected = 241.3 if CP.brand == "mazda" and item.unit == Unit.kpa else None
      assert item.reference == (pytest.approx(expected, abs=0.05) if expected else None)


def test_mazda_values():
  page = Page(MAZDA.MAZDA_CX5_2022)
  page.send("CHECK_AND_TEMP", COOLANT_TEMP=88, OUTDOOR_TEMP=21.5)
  page.send("GEAR", GEAR_BOX=14)
  page.send("ENGINE_DATA", RPM=1500)
  assert page.readings() == {"coolantTemp": 88, "outsideTemp": 21.5, "gear": 14, "engineRpm": 1500}


@pytest.mark.parametrize("celsius", [-4.5, -0.25, 0, 38])
def test_mazda_outside_temperature_goes_below_freezing(celsius):
  page = Page(MAZDA.MAZDA_CX5_2022)
  page.send("CHECK_AND_TEMP", OUTDOOR_TEMP=celsius)
  assert page.readings()["outsideTemp"] == celsius


def test_mazda_outside_temperature_from_a_log():
  # 0x420 of a warm CX-5 on a freezing November morning, one count under 0 C
  page = Page(MAZDA.MAZDA_CX5_2022)
  page.frames([(0x420, bytes.fromhex("83ab02320001f5ff"), 0)])
  assert page.readings() == {"coolantTemp": 91, "outsideTemp": -0.25}


@pytest.mark.parametrize(("unit", "raw", "kpa"), [(0, 36, 248.2), (1, 50, 250.0), (2, 25, 250.0)])
def test_hyundai_tires_in_the_unit_the_cluster_shows(unit, raw, kpa):
  page = Page(HYUNDAI.HYUNDAI_ELANTRA)
  page.send("TPMS11", UNIT=unit, PRESSURE_FL=raw, PRESSURE_FR=raw, PRESSURE_RL=raw, PRESSURE_RR=255)
  assert page.readings() == {key: pytest.approx(kpa, abs=0.1) for key in ("tirePressureFL", "tirePressureFR", "tirePressureRL")}


def test_toyota_odometer_is_km_whatever_the_cluster_shows():
  page = Page(TOYOTA.TOYOTA_RAV4_TSS2)
  page.send("UI_SETTING", ODOMETER=1000, UNITS=1)
  assert page.readings() == {"odometer": 1000}
  page.send("UI_SETTING", ODOMETER=1000, UNITS=2)
  assert page.readings() == {"odometer": pytest.approx(1609.344)}


def test_a_fault_code_is_not_a_reading():
  page = Page(VW.VOLKSWAGEN_GOLF_MK7)
  page.send("Motor_07", MO_Kuehlmittel_Temp=90, MO_Oel_Temp=95)
  assert page.readings() == {"coolantTemp": 90, "oilTemp": 95}
  # raw 254 "Init" and 253 "nicht verbaut"
  page.send("Motor_07", MO_Kuehlmittel_Temp=142.5, MO_Oel_Temp=193)
  assert page.readings() == {}


def test_the_next_source_stands_in_for_a_message_this_car_does_not_send():
  page = Page(HYUNDAI.HYUNDAI_ELANTRA)
  page.send("EMS14", VB=14.0)
  assert page.readings() == {"batteryVoltage": pytest.approx(14.0, abs=0.06)}
  page.send("BAT11", BAT_SNSR_V=12.5)
  assert page.readings() == {"batteryVoltage": pytest.approx(12.5, abs=0.06)}


def test_a_message_that_stops_coming_loses_its_reading():
  page = Page(FORD.FORD_ESCAPE_MK4)
  page.send("Cluster_Info1_FD1", OdometerMasterValue=12345)
  assert page.readings() == {"odometer": 12345}
  page.nanos += BROADCAST_FRESH_NANOS
  page.frames([])
  assert page.readings() == {}


def test_other_buses_are_not_read():
  page = Page(MAZDA.MAZDA_CX5_2022)
  page.send("ENGINE_DATA", bus=2, RPM=1500)
  assert page.readings() == {}


@pytest.mark.parametrize("platform", [MAZDA.MAZDA_CX5_2022, HYUNDAI.HYUNDAI_ELANTRA, VW.VOLKSWAGEN_GOLF_MK7])
def test_the_page_cannot_invalidate_the_car(platform):
  """carState.canValid comes from the car's own parsers: the page must leave them exactly as they were, also while
  frames with a bad checksum and counter go past."""
  watched, alone = car(platform), car(platform)
  info = VehicleInfo(watched.CP, watched.CP_SP, watched.can_parsers)
  addresses = list(info.cp.addresses)
  for i in range(1, 200):
    packets = [(i * FRAME, [(a, bytes([i % 256] * info.cp.message_states[a].size), info.cp.bus) for a in addresses])]
    info.update(packets)
    CS, CS_alone = watched.update(packets)[0], alone.update(packets)[0]
    assert (CS.canValid, CS.canTimeout) == (CS_alone.canValid, CS_alone.canTimeout)
  for bus, cp in watched.can_parsers.items():
    assert cp.addresses == alone.can_parsers[bus].addresses
