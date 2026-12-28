"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The vehicle page's tire reads: when the car is asked, and what its answers read as.
"""
import pytest

from opendbc.car.mazda.tests.conftest import car_interface, car_params
from opendbc.car.mazda.values import CAR, MazdaFlags, MazdaSafetyFlags
from opendbc.sunnypilot.car.vehicle_info import VehicleInfo

DIDS = [0x05, 0x06, 0x07, 0x08, 0x0A, 0x0B, 0x0C, 0x0D]
TIRE_KEYS = {f"tire{kind}{wheel}" for kind in ("Pressure", "Temp") for wheel in ("FL", "FR", "RL", "RR")}
HZ = 100


class Car:
  """A car on the bus of an open page: answers each read with raw[did], or not at all when that is None."""

  def __init__(self, raw):
    CI = car_interface(alpha_long=False)
    self.info = VehicleInfo(CI.CP, CI.CP_SP, CI.can_parsers)
    self.raw = raw
    self.frame = 0
    self.sent = []   # (seconds, DID low byte)

  def answer(self, dat, bus=0):
    self.info.update([(int((self.frame + 1) * 1e9 / HZ), [(0x728, dat, bus)])])

  def run(self, seconds, allowed=True):
    for _ in range(int(seconds * HZ)):
      sends = self.info.can_sends(allowed)
      self.info.update([(int((self.frame + 1) * 1e9 / HZ), [])])
      for addr, dat, bus in sends:
        assert (addr, bus, dat[:3], dat[4:]) == (0x720, 0, bytes([0x03, 0x22, 0x2A]), bytes(4)), "the one shape panda safety passes"
        self.sent.append((self.frame / HZ, dat[3]))
        if (raw := self.raw.get(dat[3])) is not None:
          self.answer(bytes([0x04, 0x62, 0x2A, dat[3], raw, 0, 0, 0]))
      self.frame += 1

  def readings(self):
    return {key: value for key, value, valid in self.info.values() if valid}


def test_a_round_on_opening_and_another_every_30_s():
  car = Car(dict.fromkeys(DIDS, 170))
  car.run(90)
  assert [did for _, did in car.sent] == DIDS * 3
  for start, reads in zip((0, 30, 60), (car.sent[:8], car.sent[8:16], car.sent[16:]), strict=True):
    times = [t for t, _ in reads]
    assert times[0] == start and times[-1] < start + 2
    assert min(b - a for a, b in zip(times, times[1:], strict=False)) >= 0.25


def test_nothing_is_asked_while_not_allowed_and_the_round_starts_over_after():
  car = Car(dict.fromkeys(DIDS, 170))
  car.run(1)
  assert len(car.sent) == 4
  car.sent.clear()
  car.run(120, allowed=False)
  assert car.sent == []
  car.run(2)
  assert [did for _, did in car.sent] == DIDS


@pytest.mark.parametrize("raw", [0xFF, None])
def test_a_car_without_sensors_is_asked_once_a_drive(raw):
  """0xFF for every tire, or no positive answer at all."""
  car = Car(dict.fromkeys(DIDS, raw))
  car.run(120)
  car.run(10, allowed=False)   # the page closed and opened again
  car.run(120)
  assert [did for _, did in car.sent] == DIDS
  assert not TIRE_KEYS & car.readings().keys()


def test_sensors_not_heard_yet_are_asked_again():
  car = Car(dict.fromkeys(DIDS, 0))
  car.run(29)
  assert not TIRE_KEYS & car.readings().keys(), "0 is not a flat tire"
  car.raw = dict.fromkeys(DIDS, 170)
  car.run(4)
  assert car.readings().keys() >= TIRE_KEYS


def test_values_and_their_wheels():
  car = Car({0x05: 170, 0x06: 171, 0x07: 172, 0x08: 173, 0x0A: 70, 0x0B: 71, 0x0C: 72, 0x0D: 40})
  car.run(2)
  assert car.readings() == pytest.approx({
    "tirePressureFL": 233.4, "tirePressureFR": 234.8, "tirePressureRL": 236.2, "tirePressureRR": 237.5,
    "tireTempFL": 20, "tireTempFR": 21, "tireTempRL": 22, "tireTempRR": -10,
  }, abs=0.05)


def test_one_dead_sensor_leaves_the_other_tires():
  car = Car({**dict.fromkeys(DIDS, 170), 0x07: 0xFF, 0x0C: 0xFF})
  car.run(40)
  assert len(car.sent) == 16
  assert TIRE_KEYS - car.readings().keys() == {"tirePressureRL", "tireTempRL"}


@pytest.mark.parametrize(("dat", "bus"), [
  ("037f223100000000", 0),   # refused: a DID the module does not know
  ("04622b05aa000000", 0),   # another DID page
  ("04622a09aa000000", 0),   # 0x2A09 is not a tire
  ("046e2a05aa000000", 0),   # another service
  ("1041622a05aa0000", 0),   # the first frame of a longer answer
  ("04622a", 0),             # cut short
  ("04622a05aa000000", 2),   # the camera's bus
])
def test_other_answers_are_not_readings(dat, bus):
  car = Car({})
  car.answer(bytes.fromhex(dat), bus)
  assert not TIRE_KEYS & car.readings().keys()


def test_a_reading_lasts_between_rounds_and_not_much_longer():
  car = Car(dict.fromkeys(DIDS, 170))
  car.run(2)
  car.run(35, allowed=False)
  assert car.readings().keys() >= TIRE_KEYS
  car.run(35, allowed=False)
  assert not TIRE_KEYS & car.readings().keys()


@pytest.mark.parametrize("platform", list(CAR))
@pytest.mark.parametrize("alpha_long", [False, True])
def test_the_panda_lets_every_mazda_ask(platform, alpha_long):
  assert car_params(platform, alpha_long=alpha_long).safetyConfigs[0].safetyParam & MazdaSafetyFlags.TPMS


def test_no_two_mazda_flags_share_a_bit():
  # IntFlag takes a second name for a used bit as an alias, silently
  for flags in (MazdaFlags, MazdaSafetyFlags):
    aliases = {name for name, flag in flags.__members__.items() if flag.name != name}
    assert not aliases, f"{flags.__name__}: {aliases}"
