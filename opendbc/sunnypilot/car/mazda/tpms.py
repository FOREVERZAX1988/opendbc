"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Tire pressures over diagnostics. Mazda does not broadcast them: each value is a UDS ReadDataByIdentifier
reply from the instrument cluster at 0x720. TireReads asks and decodes, driven by the vehicle page's reader
(sunnypilot/car/vehicle_info.py) only while the page is open, and panda safety passes exactly this shape of
frame (MAZDA_PARAM_TPMS in safety/modes/mazda_common.h).
"""
from opendbc.car import uds
from opendbc.car.can_definitions import CanData

TPMS_ADDR = 0x720
TPMS_RESPONSE_ADDR = 0x728
TPMS_BUS = 0

# ReadDataByIdentifier for DID 0x2Axx, and the head of its positive reply: 04 62 2A xx VALUE
REQUEST = bytes([3, uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER, 0x2A])
REPLY = bytes([4, uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40, 0x2A])

# The row each DID fills, 0x2A05-0x2A08 pressure and 0x2A0A-0x2A0D air temperature.
# The wheels are NOT VERIFIED. This is the order a 2025 CX-5 owner reported; OBDb (github.com/OBDb) lists a different
# order for each of the CX-3, CX-5 and CX-9, and owners say a sensor keeps its DID when the tires are rotated. One tire
# let down by a few psi settles it for a car.
DID_TO_KEY = {
  0x05: "tirePressureFL", 0x06: "tirePressureFR", 0x07: "tirePressureRL", 0x08: "tirePressureRR",
  0x0A: "tireTempFL", 0x0B: "tireTempFR", 0x0C: "tireTempRL", 0x0D: "tireTempRR",
}
PRESSURE_DIDS = (0x05, 0x06, 0x07, 0x08)

# The sensors count 350 kPa over a byte and their temperature is the count less 50: MX-5 and Mazda 3 owners' figures,
# and within 1% what rtl_433 decodes from the same VDO sensors over the air. Not checked against a gauge.
KPA_PER_COUNT = 1.373
TEMP_OFFSET_C = 50
# Not readings: 0 is a sensor not heard yet, common until the wheels turn, and 0xFF answers every DID of a
# car that has no sensors in its tires and judges pressure from wheel speed.
NOT_HEARD_RAW = 0
NO_SENSOR_RAW = 0xFF

# In control frames: a round is one read every 250 ms, 2 s in all, and starts again every 30 s
STEP_FRAMES = 25
ROUND_FRAMES = STEP_FRAMES * len(DID_TO_KEY)
CYCLE_FRAMES = 3000
# A reading stands through one missed round
FRESH_NANOS = 65_000_000_000


class TireReads:
  """The page's tire reads: when to ask, and what the car last answered."""

  def __init__(self):
    self.frame = 0            # since the page opened or the reads were last allowed
    self.no_sensors = False   # a whole round found none: not asked again this drive
    self.raw: dict[int, tuple[int, int]] = {}   # DID low byte: (value, when it came)

  def request(self, allowed: bool) -> list[CanData]:
    """The read to send on this control frame, if any. Call every frame: a frame on which it is not allowed
    starts the round over."""
    if not allowed or self.no_sensors:
      self.frame = 0
      return []
    step = self.frame % CYCLE_FRAMES
    self.frame += 1
    if step == ROUND_FRAMES:
      self.no_sensors = all(self.raw.get(did, (NO_SENSOR_RAW, 0))[0] == NO_SENSOR_RAW for did in PRESSURE_DIDS)
    if step >= ROUND_FRAMES or step % STEP_FRAMES != 0:
      return []
    did = tuple(DID_TO_KEY)[step // STEP_FRAMES]
    return [CanData(TPMS_ADDR, REQUEST + bytes([did, 0, 0, 0, 0]), TPMS_BUS)]

  def update(self, can_packets) -> None:
    for nanos, frames in can_packets:
      for addr, dat, src in frames:
        # a refusal (7F 22 NRC) and any other reply on this address read as nothing
        if addr == TPMS_RESPONSE_ADDR and src == TPMS_BUS and len(dat) >= 5 and dat[:3] == REPLY and dat[3] in DID_TO_KEY:
          self.raw[dat[3]] = (dat[4], nanos)

  def values(self, now: int) -> dict[str, float]:
    """The rows with a reading, in their units."""
    return {DID_TO_KEY[did]: raw * KPA_PER_COUNT if did in PRESSURE_DIDS else raw - TEMP_OFFSET_C
            for did, (raw, nanos) in self.raw.items() if raw not in (NOT_HEARD_RAW, NO_SENSOR_RAW) and now - nanos < FRESH_NANOS}
