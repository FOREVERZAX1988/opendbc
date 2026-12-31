from collections import deque
import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiExtFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase
from opendbc.car.byd.byd_params import BydParams
from opendbc.car.hyundai.navi_turn import NaviTurn

from opendbc.sunnypilot.car.hyundai.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.hyundai.escc import EsccCarStateBase
from opendbc.sunnypilot.car.hyundai.mads import MadsCarState
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
# How often the stock-nav tunables (speed-camera distance, navi control, school zone)
# are re-read from Params. These change rarely, so poll at ~3 s (60 frames @20 Hz)
# instead of reading Params every carstate update.
VEHICLE_SPEED_CAMERA_PARAM_UPDATE_FRAMES = 60
STANDSTILL_THRESHOLD = 12 * 0.03125

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}


# Sentinel for an invalid ESC yaw-rate reading (STAT bit clear). Must exceed
# locationd's ROTATION_SANITY_CHECK (10 rad/s) so the consumer skips it; using
# 0 here would instead inject a false high-confidence zero-yaw observation.
CHASSIS_YAW_INVALID = 100.0  # rad/s

CANFD_NAVI_PROFILE_MSG = "CANFD_NAVI_PROFILE_093"
CANFD_NAVI_STATUS_MSG = "CANFD_NAVI_STATUS_380"
CANFD_NAVI_CAMERA_ACTIVE_BIT = 0x40
CANFD_NAVI_STATUS_TIMEOUT_NS = 1_000_000_000

# PV5 wrapped-navigation HDA frame (0x364). This fork does not decode the PV5
# wrapped variant (canfd_wrapped_navi stays False), so the name is only a token.
CANFD_HDA_INFO_MSG = "CANFD_HDA_INFO_364"

# Stock-navigation camera/event tunables (carrot navi gates read these). The
# camera "kind" nibble values that mark a real speed camera; controlled-access
# road classes (highway/motorway) used to decide whether to honour the event.
VEHICLE_NAVI_CAMERA_KINDS = (1, 2, 3)
VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES = (1, 2)
VEHICLE_NAVI_CONTROLLED_ACCESS_ROAD_CLASSES = (1, 2)
VEHICLE_NAVI_CAMERA_MATCH_MARGIN = 5.0        # m tolerance matching a preview to its pass
VEHICLE_NAVI_MAX_EVENTS = 8                  # buffered navi events
VEHICLE_NAVI_MAX_EVENT_DISTANCE = 2000       # m, ignore previews farther than this
VEHICLE_NAVI_PASSED_EVENT_DISTANCE = 30      # m behind current distance counts as passed
VEHICLE_NAVI_SCHOOL_ZONE_MAX_DISTANCE = 500  # m a school-zone alert stays active
VEHICLE_NAVI_POSITION_TIMEOUT_NS = 3_000_000_000   # navi position validity
VEHICLE_NAVI_ROUTE_TIMEOUT_NS = 10_000_000_000     # navi route validity

# Ported from cp carstate.py: stock-navi curve/junction/turn horizon machinery
# (0x4BA/0x4B7/0x4B0 PROSHORT curves, 0x4B9/0x4B5 CalculatedRoute, 0x4A3/0x364
# HDA LinkClass/FrwInfo, 0x4BF stub junctions). The EV4/wrapped variants
# (0x094/0x099/0x09A/0x098 24/32-byte frames) stay out of this fork; cp's
# legacy-CAN-FD branches are ported verbatim instead.
LEGACY_NAVI_PROSHORT_MSG = "NEW_MSG_4BA"
LEGACY_NAVI_PROSHORT_4B7_MSG = "NEW_MSG_4B7"  # Alternate 8-byte PROSHORT address (e.g., GV80), selected by receipt.
LEGACY_NAVI_RAMP_4B0_MSG = "NEW_MSG_4B0"      # Alternate 8-byte ramp PROSHORT address (path=9, e.g., GV80), selected by receipt.
LEGACY_NAVI_STUB_MSG = "NEW_MSG_4BF"
LEGACY_NAVI_SEGMENT_4B5_MSG = "NEW_MSG_4B5"
LEGACY_NAVI_HDA_INFO_MSG = "HDA_INFO_4A3"
VEHICLE_NAVI_SEGMENT_4B5_ACTIVE_MASK = 0x08  # BYTE_5 bit 3
VEHICLE_NAVI_SEGMENT_4B5_TIMEOUT_NS = 600_000_000_000
VEHICLE_NAVI_MAX_CURVES = 128
VEHICLE_NAVI_CURVE_MAX_STORED_SPEED = 150.0  # R >= 800 m straight/ultra-gentle samples never trigger decel
VEHICLE_NAVI_CURVE_MAX_DISTANCE = 8190.0  # 13-bit offset; 8191 is the invalid sentinel
VEHICLE_NAVI_CURVE_RADIUS_SCALE = 3.8  # Empirical Hyundai/Kia CAN-FD scale: R ~= 3.8 * |v0 - 511| m (calibrated against EV4 IMU)
VEHICLE_NAVI_CURVE_DISTANCE_FACTOR = 2.0
VEHICLE_NAVI_CURVE_SHORT_SPOT_MAX_DISTANCE = 10.0
VEHICLE_NAVI_CURVE_SHORT_SPOT_MAX_SPEED = 60.0
VEHICLE_NAVI_CURVE_LOOKUP_BP = (
  0.0, 1.0 / 800.0, 1.0 / 670.0, 1.0 / 560.0, 1.0 / 440.0, 1.0 / 360.0,
  1.0 / 265.0, 1.0 / 190.0, 1.0 / 135.0, 1.0 / 85.0, 1.0 / 55.0, 1.0 / 30.0, 1.0 / 25.0,
)
VEHICLE_NAVI_CURVE_LOOKUP_VALS = (
  300.0, 150.0, 120.0, 110.0, 100.0, 90.0, 80.0, 70.0, 60.0, 50.0, 40.0, 15.0, 5.0,
)
VEHICLE_NAVI_CURVE_ALLOWED_LINK_CLASSES = VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES  # Freeway (1), IC (2), JC (3)
VEHICLE_NAVI_CURVE_SEGMENT_TIMEOUT_NS = 600_000_000_000  # 0x099/0x4B9 ADASIS SEGMENT is event-driven (~300s refresh); 0x364/0x4A3 2s gates liveness
VEHICLE_NAVI_RAMP_FRWINFO_VALUES = (1, 2, 3, 4)  # Fork warning within ~500 m
VEHICLE_NAVI_RAMP_HOLD_NS = 6_000_000_000  # Keep armed ramp preview across blinker-off -> ramp-entry handoff
VEHICLE_NAVI_RAMP_TBT_JUNCTION_TOLERANCE = 200.0  # Allow TBT rounding and taper/turn-point offsets
VEHICLE_NAVI_RAMP_TBT_HOLD_POSITION_TOLERANCE = 60.0
VEHICLE_NAVI_RAMP_TBT_MAX_DISTANCE = 500.0  # Arm ramp curves automatically when 0x2A3 TBT exit matches within 500 m
VEHICLE_NAVI_RAMP_PROMOTE_TBT_NEAR_M = 60.0  # TBT exit counted down to within this distance ...
VEHICLE_NAVI_RAMP_PROMOTE_WINDOW_M = 200.0  # ... no more than this far back when the horizon reset arrives
VEHICLE_NAVI_RAMP_ENTRY_NEAR_M = 25.0
VEHICLE_NAVI_RAMP_TBT_ONLY_MAX_DISTANCE = 300.0
VEHICLE_NAVI_RAMP_TBT_ONLY_START_BEFORE_M = 100.0  # first ramp curve may start this far before the TBT point ...
VEHICLE_NAVI_RAMP_TBT_ONLY_START_AFTER_M = 250.0   # ... or this far after it
VEHICLE_NAVI_RAMP_TBT_ONLY_PASSED_EXIT_M = 300.0
VEHICLE_NAVI_RAMP_ENTRY_YAW_RAD_S = 0.018  # About 1 deg/s, toward the matched exit
VEHICLE_NAVI_RAMP_PROMOTED_TIMEOUT_NS = 12_000_000_000
VEHICLE_NAVI_HDA_TIMEOUT_NS = 2_000_000_000
VEHICLE_NAVI_STUB_EXIT_BRANCH_TYPE = 0x49
VEHICLE_NAVI_STUB_MERGE_BRANCH_TYPE = 0x01
VEHICLE_NAVI_JUNCTION_MAX_DISTANCE = 2500.0
VEHICLE_NAVI_MAX_JUNCTIONS = 16


def is_canfd_navi_camera_active(values) -> bool:
  return bool(int(values.get("CAMERA_STATUS", 0)) & CANFD_NAVI_CAMERA_ACTIVE_BIT)


class CarState(CarStateBase, EsccCarStateBase, MadsCarState, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    EsccCarStateBase.__init__(self)
    MadsCarState.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0

    self.cruise_info = {}

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)
    # Persistent openpilot Params for the stock-nav CAN tunables below;
    # CarControllerParams only carries tuning constants (e.g. STEER_THRESHOLD).
    self.op_params = BydParams()

    # Stock-navigation CAN state (cp L6). Only the legacy 0x4BE-family profile exists here;
    # the PV5 wrapped-navigation variant is not in this fork.
    self.navi_profile_msg = "NEW_MSG_4BE"
    self.navi_position_4b4 = None
    self.navi_segment_4b9 = None
    self.navi_profile_4be = None
    # Stock vNAVI curve/junction/HDA payloads (ported from cp). Decoded here so
    # the None-guarded consumers below and the curve horizon machinery run.
    self.navi_proshort_4ba = None
    self.navi_proshort_4b7 = None
    self.navi_ramp_4b0 = None
    self.navi_stub_4bf = None
    self.navi_segment_4b5 = None
    self.hda_info_4a3 = None  # 0x4A3 LinkClass/FrwInfo/SPEED_LIMIT/MapSource (legacy CAN-FD arch)
    self.hda_info_msg = LEGACY_NAVI_HDA_INFO_MSG
    self.canfd_ev4_navi = False  # EV4-only branches of the cp port never activate here
    self.pv5_section_start_prev = False
    # this fork does not decode the PV5 wrapped-navigation CAN variant, so the
    # CANFD nav section is never read from the alt/wrapped parser
    self.canfd_wrapped_navi = False
    self.totalDistance = 0.0
    self.vehicleSpeedCameraParamsCounter = 0
    self.vehicleSpeedCameraDistanceTime = 0.0
    self.vehicleNaviCanControl = min(3, max(0, self.op_params.get_int("VehicleNaviCanControl")))
    self.vehicleNaviSchoolZoneControl = self.op_params.get_bool("VehicleNaviSchoolZoneControl")
    self.vehicleNaviEvents = []
    self.vehicleNaviSegmentTimestamp = 0
    self.vehicleNaviProfileTimestamp = 0
    self.vehicleNaviAvailable = False
    self.vehicleNaviRouteResetTimestamp = 0
    self.vehicleNaviRouteState = 0
    self.vehicleNaviRoutePathIndex = None
    self.vehicleNaviRoadClass = 7
    self.vehicleNaviCameraTarget = None
    self.vehicleNaviCameraStatusEvent = None
    self.vehicleNaviCameraStatusSpeed = 0.0
    self.vehicleNaviCameraStatusTarget = None
    self.vehicleNaviSpeedZoneActive = False
    self.vehicleNaviSpeedZoneSpeed = 0.0
    self.vehicleNaviSchoolZoneActive = False
    self.vehicleNaviSchoolZoneStartDistance = 0.0
    self.vehicleNaviSchoolZoneUsesCameraStatus = False
    # Curve/junction horizon state (ported from cp carstate.py:390-434, legacy arch only).
    self.navi_turn = NaviTurn(False)  # legacy CAN-FD arch: 0x4B9 segment / 0x4BF stub / 0x4B4 position
    self.vehicleNaviSegment4b9Seen = False
    self.vehicleNaviSegment4b5Seen = False
    self.vehicleNaviSegment4b5Active = False
    self.vehicleNaviSegment4b5Timestamp = 0
    self.vehicleNaviProshortTimestamp = 0
    self.vehicleNaviProshort4b7Timestamp = 0
    self.vehicleNaviCurveSegmentTimestamp = 0
    self.vehicleNaviRampTimestamp = 0
    self.vehicleNaviRamp4b0Timestamp = 0
    self.vehicleNaviStubTimestamp = 0
    self.vehicleNaviCurves = []
    self.vehicleNaviRampCurves = []
    self.vehicleNaviJunctions = []
    self.vehicleNaviExitPoints = []
    self.vehicleNaviPassedExit = None
    self.vehicleNaviRampHoldSide = 0
    self.vehicleNaviRampHoldUntilNanos = 0
    self.vehicleNaviRampHoldTbtPosition = None
    self.vehicleNaviRampHoldTbtAnchor = None
    self.vehicleNaviPromotedCurves = []
    self.vehicleNaviRampHandoff = None
    self.vehicleNaviPromotedAt = None
    self.vehicleNaviTbtExitNearOdom = None
    # Explicit 0x2A3 TBT anchor state: this fork has no TBT parser, so the
    # anchor stays None and the curve output's TBT arming stays inert.
    self.vehicleNaviTbtAnchorKey = None
    self.vehicleNaviTbtAnchorDist = 0.0
    self.vehicleNaviTbtAnchorOdom = 0.0
    self.vehicleNaviCurveRouteActive = False
    self.vehicleNaviCurveRouteState = 3
    self.vehicleNaviCurvePathIndex = None
    self.vehicleNaviCurveSpeedFactor = 1.0
    self.vehicleNaviCurveLowerLimit = 30.0
    self.vehicleNaviCurveDecelRate = 1.2
    self.vehicleNaviCurveControlEnd = 3.0
    self.vehicleNaviRampCurveControl = True
    self._read_vehicle_navi_curve_params()

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.vEgoCluster = self.cluster_speed * speed_conv

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]

    # Chassis yaw rate from ESC ESP12 (0x220), gated on fingerprint-detected
    # capability so cars without ESP12 never touch the signal. cp decodes this
    # raw (deg/s) without conversion; carState.yawRate is rad/s, so apply
    # DEG_TO_RAD. When STAT flags an invalid reading, emit an out-of-range
    # sentinel (100 rad/s >> locationd's ROTATION_SANITY_CHECK of 10) so the
    # consumer skips the observation. Do NOT emit 0: that would be read as a
    # high-confidence "yaw is exactly zero" during a sensor fault.
    if self.CP.extFlags & HyundaiExtFlags.CHASSIS_YAW_RATE:
      yaw_rate_valid = cp.vl["ESP12"]["YAW_RATE_STAT"] != 0
      ret.yawRate = cp.vl["ESP12"]["YAW_RATE"] * CV.DEG_TO_RAD if yaw_rate_valid else CHASSIS_YAW_INVALID

    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    elif not self.CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

      # The gap the PCM is set to, so CruiseHelper can follow it instead of counting
      # distance-button presses. Ported from cp carstate.py:499. 0 means the car does
      # not report one.
      ret.pcmCruiseGap = int(cp_cruise.vl["SCC11"]["TauGapSet"])

    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
    ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
    ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
    ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if (not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC) and not self.CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    # save the entire LKAS11 and CLU11
    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
      self.lda_button = cp.vl["BCM_PO_11"]["LDA_BTN"]

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    if self.CP.openpilotLongitudinalControl:
      ret.cruiseState.available = self.get_main_cruise(ret)

    CarStateExt.update_ext(self, ret, ret_sp, can_parsers, speed_conv)

    ret.blockPcmEnable = not self.recent_button_interaction()

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    return ret, ret_sp

  def update_canfd(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    # Cache this frame's stock-navigation payloads. A message that has never arrived is
    # absent from vl; once present the dict is stable and freshness is judged via ts_nanos.
    self.navi_position_4b4 = cp.vl.get("NEW_MSG_4B4")
    self.navi_segment_4b9 = cp.vl.get("NEW_MSG_4B9")
    self.navi_profile_4be = cp.vl.get("NEW_MSG_4BE")
    # Stock vNAVI curve/junction/HDA payloads (ported from cp). A message that
    # has never arrived is absent from vl; freshness is judged via ts_nanos.
    self.navi_proshort_4ba = cp.vl.get(LEGACY_NAVI_PROSHORT_MSG)
    self.navi_proshort_4b7 = cp.vl.get(LEGACY_NAVI_PROSHORT_4B7_MSG)
    self.navi_ramp_4b0 = cp.vl.get(LEGACY_NAVI_RAMP_4B0_MSG)
    self.navi_stub_4bf = cp.vl.get(LEGACY_NAVI_STUB_MSG)
    self.navi_segment_4b5 = cp.vl.get(LEGACY_NAVI_SEGMENT_4B5_MSG)
    self.hda_info_4a3 = cp.vl.get(self.hda_info_msg)

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      ret.gasPressed = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1

    ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
    ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # TODO: figure out positions
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"],
    )
    ret.standstill = cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"] <= STANDSTILL_THRESHOLD and \
                     cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"] <= STANDSTILL_THRESHOLD

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]
    ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"]
    ret.steeringTorque = cp.vl["MDPS"]["MDPS_StrTqSnsrVal"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["MDPS_LkaFailSta"] != 0

    # TODO: alt signal usage may be described by cp.vl['BLINKERS']['USE_ALT_LAMP']
    left_blinker_sig, right_blinker_sig = "LEFT_LAMP", "RIGHT_LAMP"
    if self.CP.carFingerprint == CAR.HYUNDAI_KONA_EV_2ND_GEN or self.CP_SP.flags & HyundaiFlagsSP.CCNC:
      left_blinker_sig, right_blinker_sig = "LEFT_LAMP_ALT", "RIGHT_LAMP_ALT"
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["BLINKERS"][left_blinker_sig],
                                                                      cp.vl["BLINKERS"][right_blinker_sig])
    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = bool(cp.vl["ADAS_CMD_50_50ms"]["BCW_LtIndSta"])
      ret.rightBlindspot = bool(cp.vl["ADAS_CMD_50_50ms"]["BCW_RtIndSta"])

    # cruise state
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor

      # Ported from cp carstate.py:1154. Clipped to 1..4 because DISTANCE_SETTING is a
      # raw signal and the cluster only has four gap positions; min/max rather than
      # np.clip since this module has no numpy dependency.
      ret.pcmCruiseGap = int(min(max(cp_cruise_info.vl["SCC_CONTROL"]["DISTANCE_SETTING"], 1), 4))
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    self.main_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"])
    self.lda_button = cp.vl[self.cruise_btns_msg_canfd]["LDA_BTN"]
    self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.lfa_block_msg = copy.copy(cp_cam.vl["CAM_0x362"] if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT
                                          else cp_cam.vl["CAM_0x2a4"])

    MadsCarState.update_mads_canfd(self, ret, can_parsers)

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    if self.CP.openpilotLongitudinalControl:
      ret.cruiseState.available = self.get_main_cruise(ret)

    CarStateExt.update_canfd_ext(self, ret, ret_sp, can_parsers, speed_factor)

    ret.blockPcmEnable = not self.recent_button_interaction()

    # Stock-navigation CAN state machine (cp L6). Writes the vehicleNavi*/schoolZone
    # fields carrot's navi gates read; without it those gates permanently see defaults.
    self._update_vehicle_speed_camera_params()
    self._update_vehicle_navi_events(cp, ret, False, None)

    return ret, ret_sp

  @staticmethod
  def _vehicle_speed_camera_distance_time(raw_value):
    return min(200, max(10, raw_value)) / 10.0

  @staticmethod
  def _vehicle_navi_can_control_mode(raw_value):
    return min(3, max(0, raw_value))

  def _update_vehicle_speed_camera_params(self):
    self.vehicleSpeedCameraParamsCounter += 1
    if self.vehicleSpeedCameraParamsCounter < VEHICLE_SPEED_CAMERA_PARAM_UPDATE_FRAMES:
      return False

    self.vehicleSpeedCameraParamsCounter = 0
    distance_time_tenths = self.op_params.get_int("VehicleSpeedCameraDistanceTime")
    distance_time = self._vehicle_speed_camera_distance_time(distance_time_tenths)
    changed = distance_time != self.vehicleSpeedCameraDistanceTime
    self.vehicleSpeedCameraDistanceTime = distance_time
    if changed and self.vehicleNaviCameraStatusTarget is not None:
      self.vehicleNaviCameraStatusTarget = self.totalDistance + self.vehicleNaviCameraStatusSpeed * distance_time
    vehicle_navi_can_control = self._vehicle_navi_can_control_mode(self.op_params.get_int("VehicleNaviCanControl"))
    if vehicle_navi_can_control != self.vehicleNaviCanControl:
      self.vehicleNaviCanControl = vehicle_navi_can_control
      if not vehicle_navi_can_control:
        self._clear_vehicle_navi_events()
        self._clear_vehicle_navi_speed_zone()
      elif vehicle_navi_can_control >= 2:
        self._clear_vehicle_navi_route_filtered_events()
    vehicle_navi_school_zone_control = self.op_params.get_bool("VehicleNaviSchoolZoneControl")
    if vehicle_navi_school_zone_control != self.vehicleNaviSchoolZoneControl:
      self.vehicleNaviSchoolZoneControl = vehicle_navi_school_zone_control
      if not vehicle_navi_school_zone_control:
        self._clear_vehicle_navi_school_zone()
    return changed

  def _clear_vehicle_navi_events(self):
    self.vehicleNaviEvents = []
    self.vehicleNaviCameraTarget = None
    self.vehicleNaviCameraStatusEvent = None

  def _clear_vehicle_navi_route_filtered_events(self):
    if self.vehicleNaviCanControl < 2:
      return

    filtered_types = ("bump",) if self.vehicleNaviCanControl == 2 else ("camera", "bump")
    self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents if event["type"] not in filtered_types]
    if self.vehicleNaviCameraStatusEvent is not None and self.vehicleNaviCameraStatusEvent not in self.vehicleNaviEvents:
      self.vehicleNaviCameraStatusEvent = None
      self.vehicleNaviCameraTarget = None
    if self.vehicleNaviCanControl == 3:
      self._clear_vehicle_navi_speed_zone()

  def _clear_vehicle_navi_school_zone(self):
    self.vehicleNaviSchoolZoneActive = False
    self.vehicleNaviSchoolZoneStartDistance = self.totalDistance
    self.vehicleNaviSchoolZoneUsesCameraStatus = False

  def _clear_vehicle_navi_speed_zone(self):
    self.vehicleNaviSpeedZoneActive = False
    self.vehicleNaviSpeedZoneSpeed = 0.0

  # **** Stock vNAVI curve/junction horizon (ported from cp carstate.py) ****

  def _read_op_int(self, name, default):
    value = self.op_params.get_int(name)
    return value if value else default

  def _read_op_bool(self, name, default):
    value = self.op_params.get_bool(name)
    return value if value is not None else default

  def _read_vehicle_navi_curve_params(self):
    # cp carstate.py:1116. Tunables for the curve preview math in _emit_vehicle_navi_curve.
    raw_factor = self._read_op_int("VehicleNaviCurveSpeedFactor", 100)
    raw_lower = self._read_op_int("AutoCurveSpeedLowerLimit", 30)
    raw_decel = self._read_op_int("AutoNaviSpeedDecelRate", 120)
    raw_ctrl_end = self._read_op_int("VehicleNaviCurveCtrlEnd", 3)
    self.vehicleNaviCurveSpeedFactor = min(3.0, max(0.5, raw_factor * 0.01))
    self.vehicleNaviCurveLowerLimit = max(5.0, float(raw_lower))
    self.vehicleNaviCurveDecelRate = max(0.01, raw_decel * 0.01)
    self.vehicleNaviCurveControlEnd = max(0.0, float(raw_ctrl_end))
    self.vehicleNaviRampCurveControl = self._read_op_bool("VehicleNaviRampCurveControl", True)

  def _clear_vehicle_navi_curves(self):
    self.vehicleNaviCurves = []
    self.vehicleNaviRampCurves = []
    self.vehicleNaviPromotedCurves = []
    self.vehicleNaviCurveRouteActive = False
    self.vehicleNaviCurveRouteState = 3
    self.vehicleNaviCurvePathIndex = None
    self.vehicleNaviRampHoldSide = 0
    self.vehicleNaviRampHoldUntilNanos = 0
    self.vehicleNaviRampHandoff = None
    self.vehicleNaviPromotedAt = None
    self.vehicleNaviTbtExitNearOdom = None
    self.vehicleNaviRampHoldTbtPosition = None
    self.vehicleNaviRampHoldTbtAnchor = None

  @staticmethod
  def _decode_hyundai_navi_curvature(value):
    """Decode Hyundai CAN-FD PROSHORT ptype=1 10-bit radius code: R ~= 3.8 * |v0 - 511| m (+left / -right)."""
    value = int(value)
    if not 0 <= value < 1023 or value == 511:
      return None
    coded = value - 511
    radius = abs(coded) * VEHICLE_NAVI_CURVE_RADIUS_SCALE
    return (1.0 / radius) if coded > 0 else (-1.0 / radius)

  @staticmethod
  def _decode_vehicle_navi_curve(values):
    if int(values.get("PROSHORT_PROFILE_TYPE", 0)) != 1:
      return None
    offset = int(values.get("PROSHORT_OFFSET", 8191))
    path_index = int(values.get("PROSHORT_PATH_INDEX", 63))
    distance = int(values.get("PROSHORT_DISTANCE", 1023))
    raw_curvature = int(values.get("PROSHORT_VALUE_0", 1023))
    if not 0 <= offset <= VEHICLE_NAVI_CURVE_MAX_DISTANCE or path_index in (0, 63):
      return None
    curvature = CarState._decode_hyundai_navi_curvature(raw_curvature)
    if curvature is None:
      return None
    return {
      "offset": offset,
      "path_index": path_index,
      "span": distance * VEHICLE_NAVI_CURVE_DISTANCE_FACTOR if 0 <= distance < 1023 else 0.0,
      "curvature": curvature,
      "raw_curvature": raw_curvature,
    }

  @staticmethod
  def _vehicle_navi_curve_reference_speed(curvature):
    abs_curv = abs(curvature)
    if abs_curv < 1e-7:
      return 250.0
    bp = VEHICLE_NAVI_CURVE_LOOKUP_BP
    vals = VEHICLE_NAVI_CURVE_LOOKUP_VALS
    if abs_curv >= bp[-1]:
      return vals[-1]
    for i in range(1, len(bp)):
      if abs_curv <= bp[i]:
        t = (abs_curv - bp[i - 1]) / (bp[i] - bp[i - 1])
        speed = vals[i - 1] + t * (vals[i] - vals[i - 1])
        return min(250.0, max(5.0, speed))
    return min(250.0, max(5.0, vals[-1]))

  def _add_vehicle_navi_curve(self, target_list, curve, *, is_ramp=False):
    target = self.totalDistance + curve["offset"]
    reference_speed = self._vehicle_navi_curve_reference_speed(curve["curvature"])
    # Straight / ultra-gentle highway samples (R >= 800 m, ref >= 150 km/h) never constrain speed;
    # storing them clogged the buffer and evicted distant IC/JC loop ramps on arrival (cp 000003a8).
    if reference_speed >= VEHICLE_NAVI_CURVE_MAX_STORED_SPEED:
      return
    # Ignore isolated sub-10 m turn-node discontinuities on main road, while keeping dense 10 m (dist=5) ramp samples on 0x4B0.
    short_spot = not is_ramp and 0.0 < curve["span"] < VEHICLE_NAVI_CURVE_SHORT_SPOT_MAX_DISTANCE
    if short_spot and reference_speed <= VEHICLE_NAVI_CURVE_SHORT_SPOT_MAX_SPEED:
      return
    nearest = min(target_list, key=lambda item: abs(item["target"] - target), default=None)
    if nearest is not None and abs(nearest["target"] - target) <= 2.0:
      nearest.update(target=target, span=curve["span"], curvature=curve["curvature"], speed=reference_speed)
    else:
      target_list.append({
        "target": target,
        "span": curve["span"],
        "curvature": curve["curvature"],
        "speed": reference_speed,
      })
    target_list.sort(key=lambda item: item["target"])
    while len(target_list) > VEHICLE_NAVI_MAX_CURVES:
      # Evict the gentlest (highest reference speed, farthest on ties) entry so sharp upcoming ramps are never dropped.
      drop_idx = max(range(len(target_list)), key=lambda i: (target_list[i]["speed"], target_list[i]["target"]))
      target_list.pop(drop_idx)

  @staticmethod
  def _decode_vehicle_navi_junction_zone(values):
    if int(values.get("PROSHORT_PROFILE_TYPE", 31)) != 16:
      return None
    v0 = int(values.get("PROSHORT_VALUE_0", 1023))
    if v0 not in (1, 2):
      return None
    offset = int(values.get("PROSHORT_OFFSET", 8191))
    if not 0 <= offset <= VEHICLE_NAVI_JUNCTION_MAX_DISTANCE:
      return None
    distance = int(values.get("PROSHORT_DISTANCE", 0))
    v1 = int(values.get("PROSHORT_VALUE_1", 0))
    return {
      "offset": offset,
      "path_index": int(values.get("PROSHORT_PATH_INDEX", 63)),
      "type": v0,
      "length": float(max(0, distance)) if 0 <= distance < 1023 else 0.0,
      "lane": (v1 >> 1) if 0 <= v1 < 1023 and (v1 >> 1) <= 255 else 0,
      "side": 0,
      "source": "taper",
    }

  @staticmethod
  def _decode_vehicle_navi_stub(values):
    offset = int(values.get("STUB_OFFSET", 8191))
    if not 0 <= offset <= VEHICLE_NAVI_JUNCTION_MAX_DISTANCE:
      return None
    btype = int(values.get("STUB_BRANCH_TYPE", 0xff))
    if btype not in (VEHICLE_NAVI_STUB_EXIT_BRANCH_TYPE, VEHICLE_NAVI_STUB_MERGE_BRANCH_TYPE):
      return None
    path_index = int(values.get("STUB_PATH_INDEX", 63))
    if path_index in (0, 63):
      return None
    turn_angle = float(values.get("STUB_TURN_ANGLE", 0.0))
    jtype = 1 if btype == VEHICLE_NAVI_STUB_EXIT_BRANCH_TYPE else 2
    if turn_angle > 0.0:
      side = 2
    elif turn_angle < 0.0:
      side = 1
    else:
      side = 0
    return {
      "offset": offset,
      "path_index": path_index,
      "type": jtype,
      "length": 0.0,
      "lane": 0,
      "side": side,
      "source": "stub",
    }

  def _record_vehicle_navi_exit_point(self, junction):
    # Keep raw exit branch points (stubs) and exit tapers with their own positions. The merged junction list
    # below folds a stub into a nearby taper and drops the branch position, so the earlier-exit lane-change
    # guard could not tell where an earlier exit actually leaves (cp Manjong JCT).
    if junction["type"] != 1:
      return
    source = 1 if junction["source"] == "stub" else 2
    position = self.totalDistance + junction["offset"]
    for point in self.vehicleNaviExitPoints:
      if point["source"] == source and abs(point["position"] - position) < 60.0:
        point["position"] = position
        point["length"] = junction["length"]
        if junction["side"] in (1, 2):
          point["side"] = junction["side"]
        return
    self.vehicleNaviExitPoints.append({"source": source, "side": junction["side"], "position": position,
                                       "length": junction["length"]})
    self.vehicleNaviExitPoints.sort(key=lambda item: item["position"])
    del self.vehicleNaviExitPoints[VEHICLE_NAVI_MAX_JUNCTIONS:]

  def _add_vehicle_navi_junction(self, junction):
    self._record_vehicle_navi_exit_point(junction)
    target = self.totalDistance + junction["offset"]
    length = junction["length"]
    end = target + max(30.0 if junction["source"] == "stub" else 0.0, length)
    jtype = junction["type"]
    if junction["source"] == "stub":
      nearby_tapers = [j for j in self.vehicleNaviJunctions
                       if j["type"] == jtype and j["source"] == "taper" and abs(j["start"] - target) <= 350.0]
      if nearby_tapers:
        nearest_taper = min(nearby_tapers, key=lambda j: abs(j["start"] - target))
        if junction["side"] in (1, 2):
          nearest_taper["side"] = junction["side"]
        return
      nearby_stubs = [j for j in self.vehicleNaviJunctions
                      if j["type"] == jtype and j["source"] == "stub" and abs(j["start"] - target) <= 50.0]
      if nearby_stubs:
        nearby_stubs[0].update(start=target, end=end, side=junction["side"] or nearby_stubs[0]["side"])
        return
    else:
      nearby_stubs = [j for j in self.vehicleNaviJunctions
                      if j["type"] == jtype and j["source"] == "stub" and abs(j["start"] - target) <= 350.0]
      inherited_side = next((j["side"] for j in sorted(nearby_stubs, key=lambda item: abs(item["start"] - target))
                             if j["side"] in (1, 2)), 0)
      if nearby_stubs:
        stub_set = set(map(id, nearby_stubs))
        self.vehicleNaviJunctions = [j for j in self.vehicleNaviJunctions if id(j) not in stub_set]
      nearby_tapers = [j for j in self.vehicleNaviJunctions
                       if j["type"] == jtype and j["source"] == "taper" and abs(j["start"] - target) <= 50.0]
      if nearby_tapers:
        nearby_tapers[0].update(
          start=target,
          end=max(nearby_tapers[0]["end"], end),
          lane=junction["lane"] or nearby_tapers[0]["lane"],
          side=inherited_side or nearby_tapers[0]["side"],
        )
        return
      junction = {**junction, "side": inherited_side or junction["side"]}

    self.vehicleNaviJunctions.append({
      "start": target,
      "end": end,
      "type": jtype,
      "side": junction["side"],
      "lane": junction["lane"],
      "source": junction["source"],
    })
    self.vehicleNaviJunctions.sort(key=lambda item: item["start"])
    del self.vehicleNaviJunctions[VEHICLE_NAVI_MAX_JUNCTIONS:]

  def _apply_vehicle_navi_curve_segment(self, segment, timestamp):
    self.vehicleNaviCurveSegmentTimestamp = timestamp
    route = segment["calculated_route"]
    path_index = segment["path_index"]
    if path_index in (0, 63) and route in (0, 1):
      route = 3
    if route == 1:
      if self.vehicleNaviCurveRouteState != 1 or self.vehicleNaviCurvePathIndex != path_index:
        self._clear_vehicle_navi_curves()
      self.vehicleNaviCurveRouteState = 1
      self.vehicleNaviCurveRouteActive = True
      self.vehicleNaviCurvePathIndex = path_index
    elif route == 0:
      if self.vehicleNaviCurveRouteState != 0 or self.vehicleNaviCurvePathIndex != path_index:
        self._clear_vehicle_navi_curves()
      self.vehicleNaviCurveRouteState = 0
      self.vehicleNaviCurveRouteActive = False
      self.vehicleNaviCurvePathIndex = path_index
    elif route == 2:
      promoted = self._vehicle_navi_ramp_curves_for_taken_exit(timestamp)
      self.vehicleNaviRouteResetTimestamp = timestamp
      self.vehicleNaviCurveRouteState = 2
      self.vehicleNaviCurveRouteActive = False
      self.vehicleNaviCurvePathIndex = None
      self._clear_vehicle_navi_curves()
      if promoted:
        self.vehicleNaviPromotedCurves = promoted
        self.vehicleNaviPromotedAt = (timestamp, self.totalDistance)
    else:
      self.vehicleNaviRouteResetTimestamp = timestamp
      self.vehicleNaviCurveRouteState = 3
      self.vehicleNaviCurveRouteActive = False
      self.vehicleNaviCurvePathIndex = None
      self._clear_vehicle_navi_curves()
      self.vehicleNaviPromotedCurves = []

  def _vehicle_navi_ramp_handoff_active(self, timestamp):
    handoff = getattr(self, "vehicleNaviRampHandoff", None)
    return (handoff is not None and 0 <= timestamp - handoff[0] <= VEHICLE_NAVI_RAMP_HOLD_NS and
            0 <= self.totalDistance - handoff[1] <= VEHICLE_NAVI_RAMP_PROMOTE_WINDOW_M)

  def _vehicle_navi_ramp_curves_for_taken_exit(self, timestamp):
    # Promote the armed ramp profile only when the car is demonstrably taking that exit: the ramp preview is armed
    # for a side (TBT exit or matching blinker) and the TBT exit itself was counted down to the diverge point.
    armed = self.vehicleNaviRampHoldSide in (1, 2) and (timestamp <= 0 or timestamp <= self.vehicleNaviRampHoldUntilNanos)
    near = getattr(self, "vehicleNaviTbtExitNearOdom", None)
    near_armed_exit = armed and near is not None and 0.0 <= self.totalDistance - near <= VEHICLE_NAVI_RAMP_PROMOTE_WINDOW_M
    if not (near_armed_exit or self._vehicle_navi_ramp_handoff_active(timestamp)):
      return []
    return [dict(curve) for curve in self.vehicleNaviRampCurves
            if curve["target"] + curve.get("span", 0.0) >= self.totalDistance]

  def _consume_vehicle_navi_proshort_values(self, values, timestamp):
    if timestamp <= self.vehicleNaviRouteResetTimestamp:
      return
    ptype = int(values.get("PROSHORT_PROFILE_TYPE", 0))
    if ptype == 1:
      curve = self._decode_vehicle_navi_curve(values)
      if curve is not None:
        path_matches = self.vehicleNaviCurvePathIndex is None or curve["path_index"] == self.vehicleNaviCurvePathIndex
        if path_matches:
          self._add_vehicle_navi_curve(self.vehicleNaviCurves, curve, is_ramp=False)
    elif ptype == 16:
      junction = self._decode_vehicle_navi_junction_zone(values)
      if junction is not None:
        path_matches = self.vehicleNaviCurvePathIndex is None or junction["path_index"] == self.vehicleNaviCurvePathIndex
        if path_matches:
          self._add_vehicle_navi_junction(junction)

  def _consume_vehicle_navi_proshort(self, cp):
    # Legacy 8-byte PROSHORT curves (0x4BA) plus the alternate 0x4B7 address
    # (e.g., GV80), selected by receipt rather than vehicle model (cp:1635).
    if self.navi_proshort_4ba is not None and LEGACY_NAVI_PROSHORT_MSG in cp.ts_nanos:
      timestamp = self._vehicle_navi_curve_timestamp(cp, LEGACY_NAVI_PROSHORT_MSG)
      if timestamp > self.vehicleNaviProshortTimestamp:
        self.vehicleNaviProshortTimestamp = timestamp
        self._consume_vehicle_navi_proshort_values(self.navi_proshort_4ba, timestamp)

    if (self._is_alt_legacy_navi_arch() and
        len(cp.dat.get(0x4B7, b"")) == 8 and self.navi_proshort_4b7 is not None and
        LEGACY_NAVI_PROSHORT_4B7_MSG in cp.ts_nanos):
      timestamp_4b7 = self._vehicle_navi_curve_timestamp(cp, LEGACY_NAVI_PROSHORT_4B7_MSG)
      if timestamp_4b7 > self.vehicleNaviProshort4b7Timestamp:
        self.vehicleNaviProshort4b7Timestamp = timestamp_4b7
        self._consume_vehicle_navi_proshort_values(self.navi_proshort_4b7, timestamp_4b7)

  def _consume_vehicle_navi_ramp_and_stub(self, cp):
    # Alternate 8-byte ramp PROSHORT address (0x4B0, path=9): same layout as the EV4 0x098 (cp:1651).
    if (self._is_alt_legacy_navi_arch() and
        len(cp.dat.get(0x4B0, b"")) == 8 and self.navi_ramp_4b0 is not None and
        LEGACY_NAVI_RAMP_4B0_MSG in cp.ts_nanos):
      timestamp_4b0 = self._vehicle_navi_curve_timestamp(cp, LEGACY_NAVI_RAMP_4B0_MSG)
      if timestamp_4b0 > self.vehicleNaviRamp4b0Timestamp:
        self.vehicleNaviRamp4b0Timestamp = timestamp_4b0
        if timestamp_4b0 > self.vehicleNaviRouteResetTimestamp:
          curve = self._decode_vehicle_navi_curve(self.navi_ramp_4b0)
          if curve is not None and curve["path_index"] == 9 and self.vehicleNaviCurvePathIndex == 8:
            self._add_vehicle_navi_curve(self.vehicleNaviRampCurves, curve, is_ramp=True)

    if self.navi_stub_4bf is not None:
      # A navigation burst can end in MPP/empty padding. vl contains only that
      # last frame; consume every accepted receipt without promoting MPP to TBT.
      latest = self.vehicleNaviStubTimestamp
      for timestamp, values in self._vehicle_navi_stub_batch(cp, LEGACY_NAVI_STUB_MSG):
        if timestamp <= max(self.vehicleNaviStubTimestamp, self.vehicleNaviRouteResetTimestamp):
          continue
        latest = max(latest, timestamp)
        stub = self._decode_vehicle_navi_stub(values)
        if stub is not None and (self.vehicleNaviCurvePathIndex is None or stub["path_index"] == self.vehicleNaviCurvePathIndex):
          self._add_vehicle_navi_junction(stub)
      self.vehicleNaviStubTimestamp = latest

  @staticmethod
  def _vehicle_navi_stub_batch(cp, name):
    address, size = (0x4BF, 8) if name == LEGACY_NAVI_STUB_MSG else (0x09A, 24)
    state = cp.message_states.get(address)
    values = cp.vl_all.get(name, {})
    count = len(values.get("STUB_OFFSET", ()))
    # Parser timestamps and vl_all contain only accepted frames, in the same
    # order. Do not align a truncated timestamp ring with a larger value batch.
    if state is None or state.size != size or count == 0 or count > len(state.timestamps):
      return
    if any(len(v) != count for v in values.values()):
      return
    now = cp._last_update_nanos
    for i, timestamp in enumerate(list(state.timestamps)[-count:]):
      if timestamp > 0 and 0 <= now - timestamp <= VEHICLE_NAVI_HDA_TIMEOUT_NS:
        yield timestamp, {key: samples[i] for key, samples in values.items()}

  def _vehicle_navi_hda_state(self, cp):
    if self.hda_info_4a3 is None or self.hda_info_msg not in cp.ts_nanos:
      return 0, 0, False
    ts = self._vehicle_navi_curve_timestamp(cp, self.hda_info_msg)
    now = getattr(cp, "_last_update_nanos", ts)
    if ts <= 0 or not (0 <= now - ts <= VEHICLE_NAVI_HDA_TIMEOUT_NS):
      return 0, 0, False
    return int(self.hda_info_4a3.get("LinkClass", 0)), int(self.hda_info_4a3.get("Frwinfo", 0)), True

  def _is_alt_legacy_navi_arch(self):
    # Head units that never send the standard 0x4B9 segment but do send the
    # alternate 0x4B5 segment (cp:2404, minus this fork's absent 0x4DE position).
    return (not self.canfd_wrapped_navi and not self.canfd_ev4_navi and
            not self.vehicleNaviSegment4b9Seen and self.vehicleNaviSegment4b5Seen)

  def _update_vehicle_navi_junction_output(self, ret, link_class, frw_info, hda_fresh):
    self.vehicleNaviExitPoints = [p for p in self.vehicleNaviExitPoints
                                  if p["position"] + p["length"] >= self.totalDistance - 60.0]
    ret.vehicleNaviExitPoints = [{"source": p["source"], "side": p["side"], "distance": float(p["position"] - self.totalDistance),
                                  "length": float(p["length"])} for p in self.vehicleNaviExitPoints]
    passed_exits = [j for j in self.vehicleNaviJunctions
                    if j["end"] < self.totalDistance and j["type"] == 1 and j["side"] in (1, 2)]
    if passed_exits:
      last = max(passed_exits, key=lambda j: j["end"])
      self.vehicleNaviPassedExit = (last["side"], last["end"])
    self.vehicleNaviJunctions = [j for j in self.vehicleNaviJunctions if j["end"] >= self.totalDistance]
    road_ok = hda_fresh and link_class in VEHICLE_NAVI_CURVE_ALLOWED_LINK_CLASSES
    if road_ok and self.vehicleNaviCurveRouteState in (0, 1):
      candidates = [j for j in self.vehicleNaviJunctions if j["start"] - self.totalDistance <= 600.0]
      if candidates:
        best = min(candidates, key=lambda j: (max(0.0, j["start"] - self.totalDistance), 0 if j["source"] == "taper" else 1))
        ret.vehicleNaviJunctionType = best["type"]
        ret.vehicleNaviJunctionSide = best["side"]
        ret.vehicleNaviJunctionDistance = float(max(0.0, best["start"] - self.totalDistance))
        ret.vehicleNaviJunctionLane = best["lane"]
        return
    if hda_fresh and link_class in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES and frw_info in VEHICLE_NAVI_RAMP_FRWINFO_VALUES:
      ret.vehicleNaviJunctionType = 1
      ret.vehicleNaviJunctionSide = 0
      ret.vehicleNaviJunctionDistance = 500.0
      ret.vehicleNaviJunctionLane = 0

  def _update_vehicle_navi_curve_output(self, ret, link_class, frw_info, hda_fresh, now_ns=0, *, tbt_pending=False):
    # cp carstate.py:1739. This fork has no explicit 0x2A3 TBT stream, so
    # vehicleNaviTurnInfo/Distance stay at their defaults here (-1/0.0): the
    # TBT-dependent ramp-arming branches see an inert guidance state and ramp
    # curves arm through the blinker/exit match path only, exactly as cp's
    # legacy arch does when TBT is silent.
    self.vehicleNaviCurves = [
      curve for curve in self.vehicleNaviCurves if curve["target"] + curve.get("span", 0.0) >= self.totalDistance
    ]
    self.vehicleNaviRampCurves = [
      curve for curve in self.vehicleNaviRampCurves if curve["target"] + curve.get("span", 0.0) >= self.totalDistance
    ]
    self.vehicleNaviPromotedCurves = [
      curve for curve in getattr(self, "vehicleNaviPromotedCurves", [])
      if curve["target"] + curve.get("span", 0.0) >= self.totalDistance
    ]
    curve_road_allowed = hda_fresh and link_class in VEHICLE_NAVI_CURVE_ALLOWED_LINK_CLASSES
    ret.vehicleNaviCurveRoadAllowed = curve_road_allowed
    ret.vehicleNaviCurveRouteActive = self.vehicleNaviCurveRouteActive
    ret.vehicleNaviCurveRouteState = self.vehicleNaviCurveRouteState
    ret.vehicleNaviFrwInfo = frw_info if curve_road_allowed else 0
    promoted_at = getattr(self, "vehicleNaviPromotedAt", None)
    if (not curve_road_allowed or not self.vehicleNaviRampCurveControl or
        (promoted_at is not None and (now_ns - promoted_at[0] > VEHICLE_NAVI_RAMP_PROMOTED_TIMEOUT_NS or
                                     self.totalDistance - promoted_at[1] > VEHICLE_NAVI_RAMP_PROMOTE_WINDOW_M))):
      self.vehicleNaviPromotedCurves = []
    if not curve_road_allowed or self.vehicleNaviCurveRouteState not in (0, 1):
      self.vehicleNaviRampHoldSide = 0
      self.vehicleNaviRampHoldUntilNanos = 0
      self.vehicleNaviRampHandoff = None
      if curve_road_allowed and self.vehicleNaviCurveRouteState == 2 and self.vehicleNaviPromotedCurves:
        # Between the exit's horizon reset and the new path's 0x099/0x094, the promoted ramp profile is all we know.
        self._emit_vehicle_navi_curve(ret, [(curve, True) for curve in self.vehicleNaviPromotedCurves])
      return

    candidates_raw = [(curve, False) for curve in self.vehicleNaviCurves]
    candidates_raw.extend((curve, True) for curve in self.vehicleNaviPromotedCurves)
    left_blinker = bool(getattr(ret, "leftBlinker", False))
    right_blinker = bool(getattr(ret, "rightBlinker", False))
    both_blinkers = left_blinker and right_blinker
    single_blinker = left_blinker != right_blinker
    blinker_side = 1 if left_blinker else (2 if right_blinker else 0)
    upcoming_exits = [j for j in self.vehicleNaviJunctions
                      if j["type"] == 1 and j["end"] >= self.totalDistance and j["start"] - self.totalDistance <= 600.0]
    expected_exit = next((j for j in upcoming_exits if j["side"] in (1, 2)), None)
    expected_exit_side = expected_exit["side"] if expected_exit is not None else 0

    tbt_turn_info = int(getattr(ret, "vehicleNaviTurnInfo", 0))
    tbt_turn_dist = float(getattr(ret, "vehicleNaviTurnDistance", 0.0))
    tbt_exit_side = 1 if tbt_turn_info == 3 else (2 if tbt_turn_info == 4 else 0)
    tbt_has_guidance = tbt_turn_info > 0
    # FrwInfo alone cannot identify the exit associated with a short TBT prompt.
    tbt_matches_exit = (
      expected_exit is not None and tbt_exit_side == expected_exit_side and
      0 <= tbt_turn_dist <= VEHICLE_NAVI_RAMP_TBT_MAX_DISTANCE and
      abs(tbt_turn_dist - max(0.0, expected_exit["start"] - self.totalDistance)) <= VEHICLE_NAVI_RAMP_TBT_JUNCTION_TOLERANCE
    )
    if not tbt_matches_exit and expected_exit is None and tbt_exit_side in (1, 2):
      # No lane zone/stub for this exit: accept the TBT exit when the MPP ramp profile starts at its diverge.
      tbt_point = self.totalDistance + tbt_turn_dist
      ramp_starts_at_tbt = any(tbt_point - VEHICLE_NAVI_RAMP_TBT_ONLY_START_BEFORE_M <= curve["target"] <=
                               tbt_point + VEHICLE_NAVI_RAMP_TBT_ONLY_START_AFTER_M for curve in self.vehicleNaviRampCurves)
      # The junction list is pruned after this runs, so an exit ending in this very frame is still in it.
      passed = [(j["side"], j["end"]) for j in self.vehicleNaviJunctions
                if j["type"] == 1 and j["side"] in (1, 2) and j["end"] < self.totalDistance]
      if getattr(self, "vehicleNaviPassedExit", None) is not None:
        passed.append(self.vehicleNaviPassedExit)
      other_side_exit_just_passed = any(side != tbt_exit_side and
                                        self.totalDistance - end <= VEHICLE_NAVI_RAMP_TBT_ONLY_PASSED_EXIT_M
                                        for side, end in passed)
      tbt_matches_exit = (self.vehicleNaviCurveRouteState == 0 and frw_info in VEHICLE_NAVI_RAMP_FRWINFO_VALUES and
                          0 <= tbt_turn_dist <= VEHICLE_NAVI_RAMP_TBT_ONLY_MAX_DISTANCE and ramp_starts_at_tbt and
                          not other_side_exit_just_passed)
    # Suppress highway lane-change blinker false triggers when active 0x2A3 TBT is guiding straight (9) or elsewhere.
    tbt_suppresses_blinker = tbt_pending or (tbt_has_guidance and not tbt_matches_exit)

    in_ramp_zone = frw_info in VEHICLE_NAVI_RAMP_FRWINFO_VALUES
    # On the EV4 mainline a matching blinker can also be a lane change. Wait
    # for a ramp link before using the blinker alone to admit a ramp profile.
    on_ramp = link_class in (2, 3)
    blinker_matches_exit = ((on_ramp or not self.canfd_ev4_navi) and not tbt_suppresses_blinker and single_blinker and
                            expected_exit_side in (1, 2) and blinker_side == expected_exit_side)

    # Compare odometer-relative turn points so the countdown alone cannot invalidate the hold.
    tbt_position = self.totalDistance + tbt_turn_dist
    tbt_anchor = (self.vehicleNaviTbtAnchorKey, self.vehicleNaviTbtAnchorOdom) if self.vehicleNaviTbtAnchorKey is not None else None
    same_held_tbt_exit = (
      self.vehicleNaviRampHoldTbtPosition is not None and
      tbt_exit_side == self.vehicleNaviRampHoldSide and
      (abs(tbt_position - self.vehicleNaviRampHoldTbtPosition) <= VEHICLE_NAVI_RAMP_TBT_HOLD_POSITION_TOLERANCE or
       (tbt_anchor is not None and tbt_anchor == self.vehicleNaviRampHoldTbtAnchor))
    )

    manual_hold_left_ramp = self.canfd_ev4_navi and not on_ramp and self.vehicleNaviRampHoldTbtPosition is None
    if not self.vehicleNaviRampCurveControl or both_blinkers or manual_hold_left_ramp:
      self.vehicleNaviRampHoldSide = 0
      self.vehicleNaviRampHoldUntilNanos = 0
      self.vehicleNaviRampHandoff = None
    elif self.vehicleNaviRampHoldSide in (1, 2):
      if (single_blinker and blinker_side != self.vehicleNaviRampHoldSide and not same_held_tbt_exit) or (
          expected_exit_side in (1, 2) and expected_exit_side != self.vehicleNaviRampHoldSide):
        self.vehicleNaviRampHoldSide = 0
        self.vehicleNaviRampHoldUntilNanos = 0
        self.vehicleNaviRampHandoff = None

    direct_arm = bool(self.vehicleNaviRampCurveControl and not both_blinkers and in_ramp_zone and
                      (tbt_matches_exit or blinker_matches_exit))
    if direct_arm:
      if not same_held_tbt_exit:
        self.vehicleNaviRampHandoff = None
        self.vehicleNaviTbtExitNearOdom = None
      self.vehicleNaviRampHoldTbtPosition = tbt_position if tbt_matches_exit else None
      self.vehicleNaviRampHoldTbtAnchor = tbt_anchor if tbt_matches_exit else None
      self.vehicleNaviRampHoldSide = tbt_exit_side if tbt_matches_exit else blinker_side
      self.vehicleNaviRampHoldUntilNanos = (now_ns + VEHICLE_NAVI_RAMP_HOLD_NS) if now_ns > 0 else 0
      ramp_armed = True
    else:
      hold_active = bool(self.vehicleNaviRampCurveControl and self.vehicleNaviRampHoldSide in (1, 2) and
                         now_ns > 0 and now_ns <= self.vehicleNaviRampHoldUntilNanos)
      if not hold_active and not self._vehicle_navi_ramp_handoff_active(now_ns):
        self.vehicleNaviRampHoldSide = 0
        self.vehicleNaviRampHoldUntilNanos = 0
        self.vehicleNaviRampHandoff = None
      ramp_armed = hold_active

    # Some loop connectors still report LinkClass 1. A near countdown to the
    # same armed exit, followed by yaw toward it as the fork warning clears,
    # bridges the time until the next horizon arrives.
    yaw = float(getattr(ret, "yawRate", 0.0))
    turning_toward_exit = yaw * (1.0 if tbt_exit_side == 1 else -1.0) >= VEHICLE_NAVI_RAMP_ENTRY_YAW_RAD_S
    if ramp_armed and same_held_tbt_exit and 0 <= tbt_turn_dist <= VEHICLE_NAVI_RAMP_PROMOTE_TBT_NEAR_M:
      self.vehicleNaviTbtExitNearOdom = self.totalDistance
    if (self.canfd_ev4_navi and ramp_armed and same_held_tbt_exit and
        0 <= tbt_turn_dist <= VEHICLE_NAVI_RAMP_ENTRY_NEAR_M and
        (on_ramp or (not in_ramp_zone and turning_toward_exit)) and self.vehicleNaviRampHandoff is None):
      self.vehicleNaviRampHandoff = (now_ns, self.totalDistance)
    if ramp_armed or self._vehicle_navi_ramp_handoff_active(now_ns):
      candidates_raw.extend((curve, True) for curve in self.vehicleNaviRampCurves)
    self._emit_vehicle_navi_curve(ret, candidates_raw)

  def _emit_vehicle_navi_curve(self, ret, candidates_raw):
    candidates = []
    for curve, is_ramp in candidates_raw:
      if curve["speed"] >= 250.0:
        continue
      distance = max(0.0, curve["target"] - self.totalDistance)
      target_speed = max(self.vehicleNaviCurveLowerLimit, curve["speed"] * self.vehicleNaviCurveSpeedFactor)
      safe_speed = target_speed / CV.MS_TO_KPH
      decel_distance = max(0.0, distance - safe_speed * self.vehicleNaviCurveControlEnd)
      preview_speed = math.sqrt(safe_speed ** 2 + 2.0 * self.vehicleNaviCurveDecelRate * decel_distance) * CV.MS_TO_KPH
      candidates.append((preview_speed, distance, target_speed, curve, is_ramp))

    if candidates:
      _, distance, target_speed, curve, is_ramp = min(candidates, key=lambda item: item[0])
      ret.vehicleNaviCurveDistance = distance
      ret.vehicleNaviCurveSpeed = curve["speed"]
      ret.vehicleNaviCurveTargetSpeed = target_speed
      ret.vehicleNaviCurveCurvature = curve["curvature"]
      ret.vehicleNaviCurveIsRamp = is_ramp

  @staticmethod
  def _vehicle_navi_curve_timestamp(cp, name):
    layouts = {
      LEGACY_NAVI_PROSHORT_MSG: (0x4BA, 8), LEGACY_NAVI_PROSHORT_4B7_MSG: (0x4B7, 8),
      LEGACY_NAVI_RAMP_4B0_MSG: (0x4B0, 8), LEGACY_NAVI_STUB_MSG: (0x4BF, 8),
      "NEW_MSG_4B9": (0x4B9, 8), LEGACY_NAVI_HDA_INFO_MSG: (0x4A3, 8), CANFD_HDA_INFO_MSG: (0x364, 16),
    }
    address, size = layouts[name]
    if len(cp.dat.get(address, b"")) != size:
      return 0
    stamp = CarState._vehicle_navi_message_timestamp(cp, name)
    now = getattr(cp, "_last_update_nanos", 0)
    return stamp if stamp > 0 and 0 <= now - stamp <= VEHICLE_NAVI_HDA_TIMEOUT_NS else 0

  def _update_pv5_navi_section(self, cp, cp_alt):
    # PV5 byte 10 bit 4 pulses at entry and again within the section (about
    # five seconds in the 2026-09-07 logs). Latch only its
    # rising edge, and require fresh, agreeing navigation limits to retain it.
    def fresh(parser, name, address, size):
      if parser is None:
        return False
      timestamp = self._vehicle_navi_message_timestamp(parser, name)
      age = cp._last_update_nanos - timestamp
      return (timestamp > 0 and 0 <= age <= CANFD_NAVI_STATUS_TIMEOUT_NS and
              not parser.bus_timeout and len(parser.dat.get(address, b"")) == size)

    status_valid = fresh(cp_alt, CANFD_NAVI_STATUS_MSG, 0x380, 24)
    hda_valid = fresh(cp, CANFD_HDA_INFO_MSG, 0x364, 16)
    if not status_valid or not hda_valid or self.navi_status_380 is None or self.hda_info_4a3 is None:
      self._clear_vehicle_navi_speed_zone()
      # After a dropout, observe an alert-low frame before accepting a new
      # rising edge. A repeated old high must not resurrect a released cap.
      self.pv5_section_start_prev = True
      return

    start = bool(self.navi_status_380["SECTION_ALERT"])
    rising = start and not self.pv5_section_start_prev
    self.pv5_section_start_prev = start
    speed = int(self.navi_status_380["SPEED_LIMIT"])
    valid_limit = (30 < speed <= 150 and speed % 5 == 0 and
                   speed == int(self.hda_info_4a3["SPEED_LIMIT"]) and
                   int(self.hda_info_4a3["MapSource"]) == 2)
    if not self.vehicleNaviCanControl or not valid_limit:
      self._clear_vehicle_navi_speed_zone()
      return

    speed_kph = speed if self.is_metric else speed * CV.MPH_TO_KPH
    if self.vehicleNaviSpeedZoneActive and speed_kph != self.vehicleNaviSpeedZoneSpeed:
      self._clear_vehicle_navi_speed_zone()
    if rising:
      self.vehicleNaviSpeedZoneActive = True
      self.vehicleNaviSpeedZoneSpeed = speed_kph

  @staticmethod
  def _vehicle_navi_message_timestamp(cp, name):
    return max(cp.ts_nanos.get(name, {}).values(), default=0)

  @staticmethod
  def _decode_vehicle_navi_segment(values):
    raw = sum(int(values.get(f"BYTE_{i + 1}", 0)) << (i * 8) for i in range(8))
    return {
      "offset": raw & 0x1fff,
      "path_index": (raw >> 13) & 0x3f,
      "calculated_route": (raw >> 22) & 0x3,
      "functional_road_class": (raw >> 24) & 0x7,
    }

  def _vehicle_navi_is_controlled_access_road(self):
    link_class = int(self.hda_info_4a3.get("LinkClass", 0)) if self.hda_info_4a3 is not None else 0
    return (link_class in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES or
            self.vehicleNaviRoadClass in VEHICLE_NAVI_CONTROLLED_ACCESS_ROAD_CLASSES)

  @staticmethod
  def _decode_vehicle_navi_profile(values):
    return {
      "value": int(values.get("PROLONG_VALUE", 0xffffffff)),
      "offset": int(values.get("PROLONG_OFFSET", 8191)),
      "counter": int(values.get("PROLONG_CYCLIC_COUNTER", 0)),
      "update": int(values.get("PROLONG_UPDATE", 0)),
      "path_index": int(values.get("PROLONG_PATH_INDEX", 0)),
      "profile_type": int(values.get("PROLONG_PROFILE_TYPE", 31)),
    }

  def _vehicle_navi_profile_allowed(self, event_type, profile):
    if not self.vehicleNaviCanControl:
      return False

    # Mode 1 accepts all future profiles. Mode 2 route-gates bumps, and mode 3
    # route-gates cameras and bumps. A route-gated profile must belong to the
    # currently calculated path reported by 0x4B9.
    route_required = (self.vehicleNaviCanControl == 3 or
                      (self.vehicleNaviCanControl == 2 and event_type == "bump"))
    if not route_required:
      return True
    return (self.vehicleNaviRouteState == 1 and
            profile["path_index"] == self.vehicleNaviRoutePathIndex)

  @staticmethod
  def _classify_vehicle_navi_profile(profile):
    if profile["profile_type"] != 16:
      return None

    value = profile["value"]
    if 0 < value <= 0x1ff:
      kind = value & 0xf
      speed_code = value >> 4
      if kind == 7 and profile["offset"] == 0 and 1 < speed_code <= 31:
        return "speed_limit_zone", (speed_code - 1) * 5, kind

    if not 0 < profile["offset"] <= VEHICLE_NAVI_MAX_EVENT_DISTANCE:
      return None
    if value == 6:
      return "bump", 0, 6

    if not 0 < value <= 0x1ff:
      return None
    kind = value & 0xf
    speed_code = value >> 4
    if kind not in VEHICLE_NAVI_CAMERA_KINDS or not 1 < speed_code <= 31:
      return None
    return "camera", (speed_code - 1) * 5, kind

  def _add_vehicle_navi_event(self, event_type, speed, kind, offset):
    target = self.totalDistance + offset
    for event in self.vehicleNaviEvents:
      if event["type"] == event_type and event["speed"] == speed and event["kind"] == kind and abs(event["target"] - target) < 20:
        event["target"] = target
        return

    self.vehicleNaviEvents.append({"type": event_type, "speed": speed, "kind": kind, "target": target})
    self.vehicleNaviEvents.sort(key=lambda event: event["target"])
    self.vehicleNaviEvents = self.vehicleNaviEvents[:VEHICLE_NAVI_MAX_EVENTS]

  def _update_vehicle_navi_events(self, cp, ret, speed_limit_cam, cp_alt=None):
    camera_active = self._update_vehicle_navi_events_and_speed(cp, ret, speed_limit_cam, cp_alt)
    # Geometry-derived turns are an ATC input only. Publish after existing
    # section/bump/ramp decisions (cp carstate.py:2887). Without an explicit
    # 0x2A3 TBT stream in this fork, vehicleNaviTurnSource becomes 2 when the
    # ADASIS receiver has any output.
    turn_receiver = getattr(self, "navi_turn", None)
    if turn_receiver is not None:
      link_class, _, hda_fresh = self._vehicle_navi_hda_state(cp)
      turn = turn_receiver.update(cp, self.totalDistance, hda_fresh=hda_fresh, link_class=link_class,
                                  tbt_present=ret.vehicleNaviTurnSource == 1)
      if ret.vehicleNaviTurnSource == 0:
        ret.vehicleNaviTurnSource = 2
        if turn is not None:
          ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance = turn
    return camera_active

  def _update_vehicle_navi_events_and_speed(self, cp, ret, speed_limit_cam, cp_alt=None):
    ret.speedBumpDistance = 0.0
    ret.schoolZoneActive = False
    ret.vehicleNaviActive = False
    ret.vehicleNaviSectionActive = False
    ret.vehicleNaviSpeed = 0.0
    # Curve/junction/turn horizon defaults (cp carstate.py:2906-2925). Filled by
    # the curve/junction output helpers below before any early return.
    ret.vehicleNaviCurveDistance = 0.0
    ret.vehicleNaviCurveSpeed = 0.0
    ret.vehicleNaviCurveCurvature = 0.0
    ret.vehicleNaviCurveRouteActive = self.vehicleNaviCurveRouteActive
    ret.vehicleNaviCurveRouteState = self.vehicleNaviCurveRouteState
    ret.vehicleNaviCurveTargetSpeed = 0.0
    ret.vehicleNaviCurveIsRamp = False
    ret.vehicleNaviCurveRoadAllowed = False
    ret.vehicleNaviJunctionType = 0
    ret.vehicleNaviJunctionSide = 0
    ret.vehicleNaviJunctionDistance = 0.0
    ret.vehicleNaviJunctionLane = 0
    ret.vehicleNaviFrwInfo = 0
    ret.vehicleNaviTurnInfo = -1
    ret.vehicleNaviTurnDistance = 0.0
    ret.vehicleNaviTurnNextDistance = 0.0
    ret.vehicleNaviTurnDisplayType = 0
    ret.vehicleNaviTurnSource = 0
    ret.vehicleNaviControlledAccessRoad = False
    now_ns = getattr(cp, "_last_update_nanos", 0)
    if self.canfd_wrapped_navi:
      self._update_pv5_navi_section(cp, cp_alt)
    profile_timestamp = self._vehicle_navi_message_timestamp(cp, self.navi_profile_msg)
    self.vehicleNaviAvailable = self.vehicleNaviAvailable or profile_timestamp > 0 or self.vehicleNaviSpeedZoneActive
    ret.vehicleNaviAvailable = self.vehicleNaviAvailable
    self.vehicleNaviCameraTarget = None

    # Track the current warning independently of future 0x4BE previews. A new
    # warning must not inherit a distant preview's virtual-distance origin.
    camera_status_speed = ret.speedLimit if speed_limit_cam else 0
    if camera_status_speed != self.vehicleNaviCameraStatusSpeed:
      self.vehicleNaviCameraStatusTarget = (self.totalDistance + camera_status_speed * self.vehicleSpeedCameraDistanceTime
                                            if camera_status_speed > 0 else None)
      self.vehicleNaviCameraStatusSpeed = camera_status_speed

    # 0x4B4 is periodic while the stock navigation is running. Its range
    # average speed is zero outside a section-camera zone and valid inside it.
    # It is therefore authoritative for the *current* section state; 0x4BE is
    # sparse future spot data and must not be used alone to hold this state.
    position_timestamp = self._vehicle_navi_message_timestamp(cp, "NEW_MSG_4B4")
    position_seen = position_timestamp > 0
    position_age = getattr(cp, "_last_update_nanos", position_timestamp) - position_timestamp
    position_recent = position_seen and 0 <= position_age <= VEHICLE_NAVI_POSITION_TIMEOUT_NS
    range_avg_speed = (int(self.navi_position_4b4.get("POS_RANGE_AVG_SPEED", 0))
                       if position_recent and self.navi_position_4b4 is not None else 0)
    range_section_active = 0 < range_avg_speed < 511

    if self.navi_segment_4b9 is not None:
      timestamp = self._vehicle_navi_message_timestamp(cp, "NEW_MSG_4B9")
      # Both legacy 0x4B9 and wrapped 0x099 send all-FF padding after sparse
      # route updates. It neither invalidates the route nor renews its timeout (cp).
      empty_segment = all(
        int(self.navi_segment_4b9.get(f"BYTE_{i + 1}", 0)) == 0xff for i in range(8))
      if timestamp > 0 and not empty_segment:
        self.vehicleNaviSegment4b9Seen = True
      if timestamp > self.vehicleNaviSegmentTimestamp and not empty_segment:
        self.vehicleNaviSegmentTimestamp = timestamp
        segment = self._decode_vehicle_navi_segment(self.navi_segment_4b9)
        if self._vehicle_navi_curve_timestamp(cp, "NEW_MSG_4B9"):
          self._apply_vehicle_navi_curve_segment(segment, timestamp)
        previous_route_state = self.vehicleNaviRouteState
        previous_path_index = self.vehicleNaviRoutePathIndex
        self.vehicleNaviRouteState = segment["calculated_route"]
        self.vehicleNaviRoutePathIndex = (segment["path_index"]
                                          if segment["calculated_route"] in (0, 1) else None)
        if segment["functional_road_class"] != 7:
          self.vehicleNaviRoadClass = segment["functional_road_class"]
        if segment["calculated_route"] == 2:
          self.vehicleNaviRouteResetTimestamp = timestamp
          self._clear_vehicle_navi_events()
          self._clear_vehicle_navi_speed_zone()
          self._clear_vehicle_navi_school_zone()
        elif (self.vehicleNaviCanControl >= 2 and
              (segment["calculated_route"] != 1 or
               (previous_route_state == 1 and previous_path_index != segment["path_index"]))):
          self._clear_vehicle_navi_route_filtered_events()

    route_age = getattr(cp, "_last_update_nanos", max(profile_timestamp, self.vehicleNaviSegmentTimestamp)) - self.vehicleNaviSegmentTimestamp
    if (self.vehicleNaviCanControl >= 2 and self.vehicleNaviRouteState == 1 and
        (route_age < 0 or route_age > VEHICLE_NAVI_ROUTE_TIMEOUT_NS)):
      self.vehicleNaviRouteState = 0
      self.vehicleNaviRoutePathIndex = None
      self._clear_vehicle_navi_route_filtered_events()

    # Alternate 8-byte SEGMENT address (0x4B5, e.g., GV80): some head units never
    # send 0x4B9; BYTE_5 bit 3 carries guidance-active instead of calculated_route.
    # Gated on 0x4B9 never having been seen, exactly like cp's alt-arch detection
    # (cp carstate.py:3032-3110); the GV80 road-horizon helper is not ported.
    if (not self.vehicleNaviSegment4b9Seen and self.navi_segment_4b5 is not None and
        (len(cp.dat.get(0x4B5, b"")) == 8 or self.vehicleNaviSegment4b5Seen)):
      timestamp_4b5 = (self._vehicle_navi_message_timestamp(cp, LEGACY_NAVI_SEGMENT_4B5_MSG)
                       if len(cp.dat.get(0x4B5, b"")) == 8 else 0)
      if timestamp_4b5 > self.vehicleNaviSegment4b5Timestamp:
        self.vehicleNaviSegment4b5Timestamp = timestamp_4b5
        segment_4b5 = self._decode_vehicle_navi_segment(self.navi_segment_4b5)
        road_class_4b5 = int(self.navi_segment_4b5.get("BYTE_5", 0)) & 0x7
        if (segment_4b5["path_index"] not in (0, 63) and
            segment_4b5["offset"] != 8191 and road_class_4b5 != 7):
          self.vehicleNaviSegment4b5Seen = True
        if (self.vehicleNaviSegment4b5Seen and segment_4b5["path_index"] not in (0, 63) and
            segment_4b5["offset"] != 8191 and road_class_4b5 != 7):
          self._apply_vehicle_navi_curve_segment(
            {"calculated_route": 1 if bool(int(self.navi_segment_4b5.get("BYTE_5", 0)) & VEHICLE_NAVI_SEGMENT_4B5_ACTIVE_MASK) else 0,
             "path_index": segment_4b5["path_index"]},
            timestamp_4b5,
          )
          # 0x4B5 also carries STUB diverge (0x49) / merge (0x01) branch type in byte 3 and turn angle in byte 5.
          dat_4b5 = cp.dat.get(0x4B5, b"")
          if len(dat_4b5) == 8 and timestamp_4b5 > self.vehicleNaviRouteResetTimestamp:
            raw_4b5 = int.from_bytes(dat_4b5, "little")
            stub_4b5 = self._decode_vehicle_navi_stub({
              "STUB_OFFSET": raw_4b5 & 0x1fff,
              "STUB_PATH_INDEX": (raw_4b5 >> 13) & 0x3f,
              "STUB_BRANCH_TYPE": dat_4b5[3],
              "STUB_TURN_ANGLE": int.from_bytes(dat_4b5[5:6], "little", signed=True) * 1.40625,
            })
            if stub_4b5 is not None and (self.vehicleNaviCurvePathIndex is None or stub_4b5["path_index"] == self.vehicleNaviCurvePathIndex):
              self._add_vehicle_navi_junction(stub_4b5)
          guidance_active = bool(int(self.navi_segment_4b5.get("BYTE_5", 0)) & VEHICLE_NAVI_SEGMENT_4B5_ACTIVE_MASK)
          if guidance_active:
            self.vehicleNaviSegmentTimestamp = timestamp_4b5
            previous_route_state = self.vehicleNaviRouteState
            previous_path_index = self.vehicleNaviRoutePathIndex
            self.vehicleNaviRouteState = 1
            self.vehicleNaviRoutePathIndex = segment_4b5["path_index"]
            self.vehicleNaviSegment4b5Active = True
            if (self.vehicleNaviCanControl >= 2 and previous_route_state == 1 and
                previous_path_index != self.vehicleNaviRoutePathIndex):
              self._clear_vehicle_navi_route_filtered_events()
          else:
            if self.vehicleNaviSegment4b5Active:
              self.vehicleNaviRouteResetTimestamp = timestamp_4b5
              self.vehicleNaviRouteState = 2
              self.vehicleNaviRoutePathIndex = None
              self._clear_vehicle_navi_events()
              self._clear_vehicle_navi_curves()
              self._clear_vehicle_navi_speed_zone()
              self._clear_vehicle_navi_school_zone()
            self.vehicleNaviSegment4b5Active = False
    elif (self.vehicleNaviSegment4b5Active and
          getattr(cp, "_last_update_nanos", 0) - self.vehicleNaviSegmentTimestamp > VEHICLE_NAVI_SEGMENT_4B5_TIMEOUT_NS):
      # Guidance ended: the 0x4B5 stream itself stops, so treat stream loss as route end.
      self.vehicleNaviRouteResetTimestamp = getattr(cp, "_last_update_nanos", 0)
      self.vehicleNaviRouteState = 2
      self.vehicleNaviRoutePathIndex = None
      self.vehicleNaviSegment4b5Active = False
      self._clear_vehicle_navi_events()
      self._clear_vehicle_navi_curves()
      self._clear_vehicle_navi_speed_zone()
      self._clear_vehicle_navi_school_zone()

    # Curve route liveness: 0x4B9 is event-driven (~300 s refresh), so only a
    # hard timeout demotes the curve horizon to invalid (cp carstate.py:3140).
    curve_route_age = getattr(cp, "_last_update_nanos", 0) - self.vehicleNaviCurveSegmentTimestamp
    if self.vehicleNaviCurveRouteState in (0, 1) and not 0 <= curve_route_age <= VEHICLE_NAVI_CURVE_SEGMENT_TIMEOUT_NS:
      self.vehicleNaviCurveRouteState = 3
      self.vehicleNaviCurveRouteActive = False
      self.vehicleNaviCurvePathIndex = None
      self._clear_vehicle_navi_curves()

    self._consume_vehicle_navi_proshort(cp)
    self._consume_vehicle_navi_ramp_and_stub(cp)
    link_class, frw_info, hda_fresh = self._vehicle_navi_hda_state(cp)
    self._update_vehicle_navi_curve_output(ret, link_class, frw_info, hda_fresh, now_ns=now_ns)
    self._update_vehicle_navi_junction_output(ret, link_class, frw_info, hda_fresh)
    ret.vehicleNaviControlledAccessRoad = hda_fresh and (
      link_class == 1 or
      (position_recent and self.vehicleNaviSegmentTimestamp > 0
       and 0 <= now_ns - self.vehicleNaviSegmentTimestamp <= VEHICLE_NAVI_HDA_TIMEOUT_NS
       and self.vehicleNaviRouteState in (0, 1) and self.navi_segment_4b9 is not None
       and self.vehicleNaviRoadClass in VEHICLE_NAVI_CONTROLLED_ACCESS_ROAD_CLASSES)
    )

    on_controlled_access_road = self._vehicle_navi_is_controlled_access_road()
    if on_controlled_access_road:
      self._clear_vehicle_navi_school_zone()
    if not (self.vehicleNaviCanControl or self.vehicleNaviSchoolZoneControl):
      return False

    if self.navi_profile_4be is not None:
      timestamp = profile_timestamp
      if timestamp > self.vehicleNaviProfileTimestamp:
        self.vehicleNaviProfileTimestamp = timestamp
        profile = self._decode_vehicle_navi_profile(self.navi_profile_4be)
        event = self._classify_vehicle_navi_profile(profile)
        if event is not None and timestamp > self.vehicleNaviRouteResetTimestamp:
          if event[0] == "speed_limit_zone":
            if self.vehicleNaviZoneControlSupported:
              if self._vehicle_navi_profile_allowed("camera", profile) and event[1] > 30:
                self.vehicleNaviSpeedZoneActive = True
                self.vehicleNaviSpeedZoneSpeed = event[1]
              if self.vehicleNaviSchoolZoneControl:
                # 0x77 describes a generic 30 km/h zone and also appears outside
                # school zones. Only use it for the school cap while 0x4A3
                # independently confirms an active 30 km/h camera/zone.
                if event[1] == 30 and speed_limit_cam and ret.speedLimit == 30 and not on_controlled_access_road:
                  self.vehicleNaviSchoolZoneActive = True
                  self.vehicleNaviSchoolZoneStartDistance = self.totalDistance
                  self.vehicleNaviSchoolZoneUsesCameraStatus = True
                else:
                  self._clear_vehicle_navi_school_zone()
          elif self._vehicle_navi_profile_allowed(event[0], profile) and (not on_controlled_access_road or
                                                                          (event[0] != "bump" and not (event[0] == "camera" and event[1] == 30))):
            self._add_vehicle_navi_event(*event, profile["offset"])

    if position_seen:
      if not range_section_active or not self.vehicleNaviCanControl or 0 < ret.speedLimit <= 30:
        self._clear_vehicle_navi_speed_zone()
      elif 30 < ret.speedLimit < 255:
        self.vehicleNaviSpeedZoneActive = True
        self.vehicleNaviSpeedZoneSpeed = ret.speedLimit

    self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents
                              if event["target"] >= self.totalDistance - VEHICLE_NAVI_PASSED_EVENT_DISTANCE and
                              (not on_controlled_access_road or
                               (event["type"] != "bump" and not (event["type"] == "camera" and event["speed"] == 30)))]

    # 0x4BE announces cameras far enough ahead to start a smooth deceleration,
    # but its offset can point 30-40 m beyond the physical camera. Associate
    # the stock 0x4A3 camera status with the matching queued event and retire
    # that event as soon as the status ends. A same-speed profile beyond the
    # warning's initial virtual endpoint (plus offset margin) is a future
    # preview, not evidence of the current camera's distance. Keep this bound
    # fixed in traveled-distance coordinates so later profiles cannot extend it.
    status_event = self.vehicleNaviCameraStatusEvent
    if speed_limit_cam:
      if status_event is not None and status_event["speed"] != camera_status_speed:
        self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents if event is not status_event]
        status_event = None
      if status_event is None:
        matching_cameras = [event for event in self.vehicleNaviEvents
                            if event["type"] == "camera" and event["speed"] == camera_status_speed and
                            self.totalDistance - VEHICLE_NAVI_PASSED_EVENT_DISTANCE <= event["target"] <=
                            (self.vehicleNaviCameraStatusTarget or self.totalDistance) + VEHICLE_NAVI_CAMERA_MATCH_MARGIN]
        if matching_cameras:
          status_event = matching_cameras[0]
      self.vehicleNaviCameraStatusEvent = status_event
    elif status_event is not None:
      self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents if event is not status_event]
      self.vehicleNaviCameraStatusEvent = None

    upcoming = [event for event in self.vehicleNaviEvents if event["target"] > self.totalDistance]

    bumps = [event for event in upcoming if event["type"] == "bump"]
    if bumps:
      ret.speedBumpDistance = bumps[0]["target"] - self.totalDistance

    if self.vehicleNaviSpeedZoneActive and not self.canfd_wrapped_navi and (not position_seen and not speed_limit_cam):
      self._clear_vehicle_navi_speed_zone()

    if self.vehicleNaviSchoolZoneActive:
      camera_status_ended = (self.vehicleNaviSchoolZoneUsesCameraStatus and
                             (not speed_limit_cam or ret.speedLimit != 30))
      distance_expired = self.totalDistance - self.vehicleNaviSchoolZoneStartDistance >= VEHICLE_NAVI_SCHOOL_ZONE_MAX_DISTANCE
      if camera_status_ended or distance_expired:
        self._clear_vehicle_navi_school_zone()

    if self.vehicleNaviSchoolZoneControl and self.vehicleNaviSchoolZoneActive and not on_controlled_access_road:
      ret.schoolZoneActive = True
      ret.speedLimit = 30
      if self.vehicleNaviCanControl:
        ret.vehicleNaviActive = True
        ret.vehicleNaviSpeed = 30
      return False

    if self.vehicleNaviCanControl and self.vehicleNaviSpeedZoneActive:
      ret.vehicleNaviActive = True
      ret.vehicleNaviSectionActive = True
      ret.vehicleNaviSpeed = self.vehicleNaviSpeedZoneSpeed

    cameras = [event for event in upcoming if event["type"] == "camera"]
    # While 0x4A3 identifies the current camera, never replace it with a
    # different future 0x4BE event. If no exact match exists, the caller falls
    # back to the established virtual-distance calculation from 0x4A3.
    camera = self.vehicleNaviCameraStatusEvent if speed_limit_cam else (cameras[0] if cameras else None)
    if camera is not None:
      self.vehicleNaviCameraTarget = camera["target"]
      ret.speedLimit = camera["speed"]
      ret.vehicleNaviActive = True
      if ret.vehicleNaviSpeed <= 0:
        ret.vehicleNaviSpeed = camera["speed"]

    if bumps:
      ret.vehicleNaviActive = True

    return camera is not None

  def get_can_parsers_canfd(self, CP):
    # Stock-navigation position/route/profile messages registered as optional (NaN
    # frequency) from startup, so sparse profiles are not missed by dynamic timing.
    # 0x4BA/0x4B7/0x4B0/0x4BF/0x4B5/0x4A3/0x364 added with the cp curve/junction
    # horizon port; all are sparse/event-driven and optional at startup.
    msgs = [("NEW_MSG_4B4", math.nan), ("NEW_MSG_4B9", math.nan), ("NEW_MSG_4BE", math.nan),
            (LEGACY_NAVI_PROSHORT_MSG, math.nan), (LEGACY_NAVI_PROSHORT_4B7_MSG, math.nan),
            (LEGACY_NAVI_RAMP_4B0_MSG, math.nan), (LEGACY_NAVI_STUB_MSG, math.nan),
            (LEGACY_NAVI_SEGMENT_4B5_MSG, math.nan), (self.hda_info_msg, math.nan),
            (CANFD_HDA_INFO_MSG, math.nan)]
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        # this message is 50Hz but the ECU frequently stops transmitting for ~0.5s
        ("CRUISE_BUTTONS", 1)
      ]
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).CAM),
    }

  def get_can_parsers(self, CP, CP_SP):
    if CP.flags & HyundaiFlags.CANFD:
      return {**self.get_can_parsers_canfd(CP), **CarStateExt.get_parser(CP, CP_SP)}

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
