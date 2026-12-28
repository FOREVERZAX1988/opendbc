"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The rows of the vehicle page: read-only values the car already sends, for the driver to look at.

One table for every car. A row lists the places the DBCs in opendbc carry its value, and a car gets the
rows its own DBC has. Nothing here goes back into control: VehicleInfo parses into its own CANParser,
which checks no alive time, checksum or counter, so a message this car does not send leaves a row
without a value and never touches carState.canValid.
"""
from dataclasses import dataclass, field, replace
from enum import StrEnum, auto

from opendbc.can.dbc import DBC
from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.values import PLATFORMS
from opendbc.sunnypilot.car.mazda.tpms import DID_TO_KEY as MAZDA_TIRE_KEYS, TireReads


class ItemGroup(StrEnum):
  tires = auto()
  temperatures = auto()
  powertrain = auto()


class Unit(StrEnum):
  none = auto()
  kpa = auto()
  celsius = auto()
  rpm = auto()
  percent = auto()
  volt = auto()
  km = auto()
  gear = auto()


@dataclass(frozen=True)
class Signal:
  """One place a DBC carries a row's value: signal * scale + offset is in the row's unit. A signal the DBC
  decodes wrong is fixed in the DBC, so scale and offset only convert units."""
  msg: str
  sig: str
  scale: float = 1.0
  offset: float = 0.0
  when: tuple[str, int] | None = None   # only while this signal of the same message has this value: the unit the car sends in


@dataclass(frozen=True)
class VehicleInfoItem:
  key: str            # the wire key, and the UI's
  label: str          # English
  group: ItemGroup
  unit: Unit
  low: float          # a value outside low..high is a DBC's "init" or "fault" code, not a reading
  high: float
  signals: tuple[Signal, ...] = ()   # the first one with a reading is shown
  decimals: int = 0
  states: dict[int, str] = field(default_factory=dict)
  reference: float | None = None     # what the value should be, where that is known


# codes shared by every DBC listed for the engaged gear; anything else is no reading
GEARS = {0: "P/N", **{i: str(i) for i in range(1, 11)}, 14: "R"}

PSI = 6.894757


def _tire(position: str, name: str, hyundai: str, ford: str) -> VehicleInfoItem:
  # hyundai_can: the byte counts 1 psi, 5 kPa or 0.1 bar by the UNIT the cluster shows, as the Korean openpilot forks read it
  return VehicleInfoItem(f"tirePressure{position}", f"{name} pressure", ItemGroup.tires, Unit.kpa, 1, 1000, (
    Signal("TPMS11", hyundai, PSI, when=("UNIT", 0)),
    Signal("TPMS11", hyundai, 5.0, when=("UNIT", 1)),
    Signal("TPMS11", hyundai, 10.0, when=("UNIT", 2)),
    Signal("Tire_Pressure_Data_FD1", ford),
  ))


def _temp(key: str, label: str, high: float, *signals: Signal, group: ItemGroup = ItemGroup.temperatures) -> VehicleInfoItem:
  # -40 is a raw 0 under the usual offset
  return VehicleInfoItem(key, label, group, Unit.celsius, -39, high, signals)


# In display order.
ITEMS = [
  _tire("FL", "Front left", "PRESSURE_FL", "Tire_Press_LF_Data"),
  _tire("FR", "Front right", "PRESSURE_FR", "Tire_Press_RF_Data"),
  _tire("RL", "Rear left", "PRESSURE_RL", "Tire_Press_LR_OLR_Data"),
  _tire("RR", "Rear right", "PRESSURE_RR", "Tire_Press_RR_ORR_Data"),
  _temp("tireTempFL", "Front left temperature", 150, group=ItemGroup.tires),
  _temp("tireTempFR", "Front right temperature", 150, group=ItemGroup.tires),
  _temp("tireTempRL", "Rear left temperature", 150, group=ItemGroup.tires),
  _temp("tireTempRR", "Rear right temperature", 150, group=ItemGroup.tires),

  _temp("coolantTemp", "Coolant", 140,
        Signal("CHECK_AND_TEMP", "COOLANT_TEMP"),                       # mazda
        Signal("EMS12", "TEMP_ENG"),                                    # hyundai
        Signal("EngineData_6", "EngClnt_Te_Actl"),                      # ford
        Signal("ECMEngineCoolantTemp", "EngineCoolantTemp"),            # gm
        Signal("Motor_07", "MO_Kuehlmittel_Temp"),                      # vw mqb, mlb
        Signal("Motor_2", "MO2_Kuehlm_T"),                              # vw pq
        Signal("Engine_Temp", "Coolant_Temp"),                          # subaru before global
        Signal("Dat_CMM", "P005_CEngDst_tSens")),                       # psa
  _temp("oilTemp", "Engine oil", 150,
        Signal("EMS19", "CR_Ems_EngOilTemp"),
        Signal("EngineData_6", "EngOil_Te_Actl"),
        Signal("Motor_07", "MO_Oel_Temp"),
        Signal("Kombi_2", "Oeltemperatur_4_1"),
        Signal("Engine_Temp", "Oil_Temp"),
        Signal("Dat_CMM", "P011_Oil_tSwmp")),
  _temp("transmissionTemp", "Transmission oil", 150,
        Signal("TCU11", "TEMP_AT"),
        Signal("TransGearData", "GboxOil_Te_Actl"),
        Signal("Getriebe_14", "GE_Sumpftemperatur"),                    # vw mqb
        Signal("Getriebe_04", "GE_Sumpftemperatur")),                   # vw mlb
  _temp("batteryTemp", "Battery temperature", 80,
        Signal("Battery_Traction_4_FD1", "BattTrac_Te_Actl"),
        Signal("BMS_Hybrid_01", "BMS_Temperatur"),
        Signal("Battery_Temperatures", "Battery_Max_Temp")),            # vw meb
  _temp("outsideTemp", "Outside", 60,
        Signal("CHECK_AND_TEMP", "OUTDOOR_TEMP"),
        Signal("DATC11", "CR_Datc_OutTempC"),
        Signal("FATC11", "CR_Fatc_OutTemp"),
        Signal("Climate_Control_Data_FD1", "Outside_Air_Temp_Stat"),
        Signal("EngineClimateData", "AirAmb_Te_Actl"),
        Signal("Kombi_02", "KBI_Aussen_Temp_gef"),
        Signal("Kombi_2", "Aussentemperatur_gefiltert"),
        Signal("Klima_Sensor_02", "BCM1_Aussen_Temp_ungef"),            # vw meb
        Signal("Gateway_72", "BCM1_Aussen_Temp_ungef"),
        Signal("BCM_Status", "BCM_AmbientAirTemperature"),              # rivian
        Signal("Contexte1_5B2", "P146_Com_tEnvT")),
  _temp("cabinTemp", "Cabin", 80,
        Signal("DATC11", "CF_Datc_IncarTemp")),

  VehicleInfoItem("gear", "Gear", ItemGroup.powertrain, Unit.gear, 0, 14, (
    Signal("GEAR", "GEAR_BOX"),
    Signal("TCU12", "CUR_GR"),
    Signal("PowertrainData_10", "GearPos_D_Actl"),
  ), states=GEARS),
  VehicleInfoItem("engineRpm", "Engine speed", ItemGroup.powertrain, Unit.rpm, 0, 8100, (
    Signal("ENGINE_DATA", "RPM"),
    Signal("EMS11", "N"),
    Signal("EngVehicleSpThrottle", "EngAout_N_Actl"),
    Signal("ECMEngineStatus", "EngineRPM"),
    Signal("POWERTRAIN_DATA", "ENGINE_RPM"),                            # honda
    Signal("ENGINE_RPM", "RPM"),                                        # toyota
    Signal("Throttle", "Engine_RPM"),                                   # subaru
    Signal("ECM_1", "ENGINE_RPM"),                                      # chrysler
    Signal("Motor_04", "MO_Anzeigedrehz"),
    Signal("Motor_1", "Motordrehzahl"),
    Signal("Dyn_CMM", "P000_Com_nEng"),
  )),
  VehicleInfoItem("fuelLevel", "Fuel", ItemGroup.powertrain, Unit.percent, 0, 100, (
    Signal("Cluster_Info_3_FD1", "FuelLvl_Pc_Dsply"),
    Signal("Kombi_03", "KBI_Tankfuellstand_Prozent"),
  )),
  VehicleInfoItem("batteryCharge", "Battery charge", ItemGroup.powertrain, Unit.percent, 0, 100, (
    Signal("Battery_Traction_4_FD1", "BattTracSoc2_Pc_Actl"),
  )),
  VehicleInfoItem("range", "Range", ItemGroup.powertrain, Unit.km, 1, 2000, (
    Signal("IPC_Send_Signals_2_FD1", "FuelRange_L_Dsply"),
    Signal("MtrTrac_Data2_FD1", "VehElRnge_L_Dsply"),
  )),
  VehicleInfoItem("batteryVoltage", "12 V battery", ItemGroup.powertrain, Unit.volt, 5, 20, (
    Signal("BAT11", "BAT_SNSR_V"),
    Signal("EMS14", "VB"),
    Signal("EV_PC2", "CR_Ldc_ActVol_LS_V"),
    Signal("Body_Info_4_FD1", "BattULo_U_Actl"),
    Signal("DC_Hybrid_01", "DC_HYB_uAktLV"),
    Signal("BSG_Last", "Batteriespannung_Bordnetzbatter"),
    Signal("Dat6_BSI", "P418_Com_uBattRaw"),
  ), decimals=1),
  VehicleInfoItem("odometer", "Odometer", ItemGroup.powertrain, Unit.km, 1, 1_000_000, (
    Signal("CLU12", "CF_Clu_Odometer"),
    Signal("Cluster_Info1_FD1", "OdometerMasterValue"),
    Signal("ODOMETER", "ODOMETER"),                                     # honda
    Signal("UI_SETTING", "ODOMETER", when=("UNITS", 1)),                # toyota, in the cluster's unit
    Signal("UI_SETTING", "ODOMETER", 1.609344, when=("UNITS", 2)),
    Signal("Kombi_02", "KBI_Kilometerstand"),
    Signal("Kombi_3", "Kilometerstand"),
    Signal("Diagnose_01", "KBI_Kilometerstand"),
    Signal("DAT4_BSI_AEE2010", "P015_Com_lTotDst"),
  )),
]

# Rows a brand reads over diagnostics rather than off a broadcast message
DIAGNOSTIC_KEYS = {"mazda": MAZDA_TIRE_KEYS.values()}

# The pressure the brand asks for on its cars, only where it is known. Mazda: 35 psi
RECOMMENDED_PRESSURE = {"mazda": 35 * PSI}

# the bus a car's powertrain DBC is on, whichever name the brand gives it
MAIN_BUSES = (Bus.pt, Bus.main, Bus.party)

# How long a value stands without a new one: the slowest broadcasts come every few seconds, a tire read every 30 s
BROADCAST_FRESH_NANOS = 10_000_000_000
DIAGNOSTIC_FRESH_NANOS = 65_000_000_000


def get_vehicle_info_items(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> list[VehicleInfoItem]:
  """The car's rows in display order. Needs no CAN, so the UI can ask."""
  platform = PLATFORMS.get(CP.carFingerprint)
  dbc_dict = platform.config.dbc_dict if platform is not None else {}
  dbc_name = next((dbc_dict[bus] for bus in MAIN_BUSES if bus in dbc_dict), None)
  if dbc_name is None:
    return []

  msgs = DBC(dbc_name).name_to_msg
  items = []
  for item in ITEMS:
    signals = tuple(s for s in item.signals if s.msg in msgs and s.sig in msgs[s.msg].sigs)
    if signals or item.key in DIAGNOSTIC_KEYS.get(CP.brand, ()):
      reference = RECOMMENDED_PRESSURE.get(CP.brand) if item.unit == Unit.kpa else None
      items.append(replace(item, signals=signals, reference=reference))
  return items


class VehicleInfo:
  """The readings behind the rows, for card to feed while the page is open. car_parsers is the car interface's,
  read here only for the bus number its powertrain DBC is on."""

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, car_parsers: dict[StrEnum, CANParser]):
    self.items = get_vehicle_info_items(CP, CP_SP)
    self.cp: CANParser | None = None
    if msgs := {signal.msg for item in self.items for signal in item.signals}:
      main = next(car_parsers[bus] for bus in MAIN_BUSES if bus in car_parsers)
      self.cp = CANParser(main.dbc_name, [(msg, float("nan")) for msg in msgs], main.bus)
      for state in self.cp.message_states.values():
        state.ignore_checksum = state.ignore_counter = True
    self.tire_reads = TireReads() if CP.brand == "mazda" else None
    self.nanos = 0

  def update(self, can_packets: list[tuple[int, list[CanData]]]) -> None:
    if can_packets:
      self.nanos = can_packets[-1][0]
    if self.cp is not None:
      self.cp.update(can_packets)
    if self.tire_reads is not None:
      self.tire_reads.update(can_packets)

  def can_sends(self, allowed: bool) -> list[CanData]:
    """The diagnostic reads to send on this control frame. Call every frame, allowed or not."""
    return self.tire_reads.request(allowed) if self.tire_reads is not None else []

  def values(self) -> list[tuple[str, float, bool]]:
    """(key, value, valid) for every row."""
    read = self.tire_reads.values() if self.tire_reads is not None else {}
    values = []
    for item in self.items:
      value = self._broadcast(item)
      if value is None and item.key in read and self.nanos - read[item.key][1] < DIAGNOSTIC_FRESH_NANOS:
        value = read[item.key][0]
      valid = value is not None and item.low <= value <= item.high
      values.append((item.key, value if valid else 0.0, valid))
    return values

  def _broadcast(self, item: VehicleInfoItem) -> float | None:
    """The first of the row's signals this car sends that carries a reading."""
    for signal in item.signals:
      vl = self.cp.vl[signal.msg]
      seen = self.cp.ts_nanos[signal.msg][signal.sig]
      if not seen or self.nanos - seen > BROADCAST_FRESH_NANOS or (signal.when is not None and vl[signal.when[0]] != signal.when[1]):
        continue
      value = vl[signal.sig] * signal.scale + signal.offset
      if item.low <= value <= item.high and (not item.states or value in item.states):
        return value
    return None
