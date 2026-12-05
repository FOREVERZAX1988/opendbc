from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen.values import DBC, CanBus, NetworkLocation, TransmissionType, GearShifter, \
                                                      CarControllerParams, VolkswagenFlags

from opendbc.sunnypilot.car.volkswagen.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.volkswagen.mads import MadsCarState

ButtonType = structs.CarState.ButtonEvent.Type


class CarState(CarStateBase, MadsCarState, CarStateExt):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    MadsCarState.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self.frame = 0
    self.eps_init_complete = False
    self.tsk_recovery_timer = 0
    self.CCP = CarControllerParams(CP)
    self.button_states = {button.event_type: False for button in self.CCP.BUTTONS}
    self.esp_hold_confirmation = False
    # 原厂 ACC_05 状态（bus2 雷达域 src=2），update_mlb 每帧刷新。
    # 默认 3（激活）避免 MLB 首帧前 carcontroller 读到 None 误降级。
    self.acc05_stock_status = 3
    self.acc05_stock_loes = False
    self.esp_standstill = False
    self.upscale_lead_car_signal = False
    self.eps_stock_values = False
    self.acc_type = 0
    self.travel_assist_available = False
    # 车距档位（ACC_02 ACC_Gesetzte_Zeitluecke，37|3）：原厂共 4 档，ZL 值=格数
    # （1=最近/1格 ... 4=最远/4格），默认 3 格（用户确认：每次上车默认 3 格，习惯按+到 4 格）。
    # 由 LS_Verstellung_Zeitluecke(20|2) 按键增减，OP 代发 ACC_02 时传给仪表。
    # 2026-08-25 开机同步：原厂 ECU 点火重置 3 格但 OP 风格带记忆——初始档位从
    # LongitudinalPersonality 反推（与 selfdrived._zeitluecke 同源 {2:4, 1:3, 0:1}），
    # 保证仪表首启即显示记忆档位，消除"仪表3格 vs OP 从容"错位。缺失/异常回落 3 格（原厂行为）。
    self.stock_zeitluecke = 3
    # 上一次已外发的档位，避免每帧重复写文件（见 update() 末尾的真值外发）
    self._zl_published = 0
    # 清掉上一趟留下的档位：本次上电、原厂 ACC 还没上电时，selfdrived 若读到过期值
    # 会把风格直接推到上一趟的档位。清空后读不到（None）就退回按键推导，等 ACC 上电
    # 由 update() 立刻写出真值。
    try:
      open("/data/params/d/MacanStockGap", "w").close()
    except OSError:
      pass
    try:
      from openpilot.common.params import Params
      _mp = Params()
      # 同步方向开关（MacanStartupGapSync）：开=OP主导——从风格记忆反推档位
      # （发 DIST 脉冲让原厂 ACC 对齐）；关=车辆主导——跟随原厂点火默认 3 格，
      # 不覆盖车辆（OP 风格由 selfdrived 重置为标准）。
      if _mp.get_bool("MacanStartupGapSync"):
        _zl_personality = _mp.get("LongitudinalPersonality", return_default=True)
        self.stock_zeitluecke = {2: 4, 1: 3, 0: 1}.get(_zl_personality, 3)
    except Exception:
      pass
    self.zeitluecke_key_last = 0
    self.curvature_meas = 0.
    self.esp_laengsbeschl = 0.0  # 原厂 ESP 纵向加速度（ESP_02），坡度补偿 v2 原厂主源
    self.is_metric = False  # upstream: ICBM set-speed step units (Kombi_01)

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]):
    if not self.CP.pcmCruise:
      for b in buttonEvents:
        # Enable OP long on falling edge of enable buttons
        if b.type in (ButtonType.setCruise, ButtonType.resumeCruise) and not b.pressed:
          return True
    return False

  def create_button_events(self, pt_cp, buttons):
    button_events = []

    for button in buttons:
      state = pt_cp.vl[button.can_addr][button.can_msg] in button.values
      if self.button_states[button.event_type] != state:
        event = structs.CarState.ButtonEvent()
        event.type = button.event_type
        event.pressed = state
        button_events.append(event)
      self.button_states[button.event_type] = state

    return button_events

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    pt_cp = can_parsers[Bus.pt]
    cam_cp = can_parsers[Bus.cam]
    ext_cp = pt_cp if self.CP.networkLocation == NetworkLocation.fwdCamera else cam_cp
    alt_cp = can_parsers[Bus.alt]

    if self.CP.flags & VolkswagenFlags.PQ:
      return self.update_pq(pt_cp, cam_cp, ext_cp)
    elif self.CP.flags & VolkswagenFlags.MLB:
      return self.update_mlb(pt_cp, cam_cp, ext_cp, alt_cp)
    elif self.CP.flags & VolkswagenFlags.MEB:
      ret, ret_sp = self.update_meb(pt_cp, cam_cp, ext_cp)
      MadsCarState.update_mads(self, ret, pt_cp)
      CarStateExt.update_ext(self, ret, ret_sp, cam_cp, ext_cp)
      return ret, ret_sp
    else:
      return self.update_mqb(pt_cp, cam_cp, ext_cp)

  def update_mqb(self, pt_cp, cam_cp, ext_cp) -> structs.CarState:
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    if self.CP.transmissionType == TransmissionType.direct:
      ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl["Motor_EV_01"]["MO_Waehlpos"], None))
    elif self.CP.transmissionType == TransmissionType.manual:
      if bool(pt_cp.vl["Gateway_72"]["BCM1_Rueckfahrlicht_Schalter"]):
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive
    else:
      ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl["Gateway_73"]["GE_Fahrstufe"], None))

    if self.CP.flags & VolkswagenFlags.KOMBI_PRESENT:
      self.upscale_lead_car_signal = bool(pt_cp.vl["Kombi_03"]["KBI_Variante"])  # Analog vs digital instrument cluster

    self.parse_wheel_speeds(ret,
      pt_cp.vl["ESP_19"]["ESP_VL_Radgeschw_02"],
      pt_cp.vl["ESP_19"]["ESP_VR_Radgeschw_02"],
      pt_cp.vl["ESP_19"]["ESP_HL_Radgeschw_02"],
      pt_cp.vl["ESP_19"]["ESP_HR_Radgeschw_02"],
    )

    if self.CP.flags & VolkswagenFlags.STOCK_HCA_PRESENT:
      ret.carFaultedNonCritical = bool(cam_cp.vl["HCA_01"]["EA_Ruckfreigabe"]) or cam_cp.vl["HCA_01"]["EA_ACC_Sollstatus"] > 0  # EA

    brake_pedal_pressed = bool(pt_cp.vl["Motor_14"]["MO_Fahrer_bremst"])
    brake_pressure_detected = bool(pt_cp.vl["ESP_05"]["ESP_Fahrer_bremst"])
    ret.brakePressed = brake_pedal_pressed or brake_pressure_detected
    ret.parkingBrake = bool(pt_cp.vl["Kombi_01"]["KBI_Handbremse"])  # FIXME: need to include an EPB check as well

    ret.doorOpen = any([pt_cp.vl["Gateway_72"]["ZV_FT_offen"],
                        pt_cp.vl["Gateway_72"]["ZV_BT_offen"],
                        pt_cp.vl["Gateway_72"]["ZV_HFS_offen"],
                        pt_cp.vl["Gateway_72"]["ZV_HBFS_offen"],
                        pt_cp.vl["Gateway_72"]["ZV_HD_offen"]])

    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      # Infostufe: BSM LED on, Warnung: BSM LED flashing
      ret.leftBlindspot = bool(ext_cp.vl["SWA_01"]["SWA_Infostufe_SWA_li"]) or bool(ext_cp.vl["SWA_01"]["SWA_Warnung_SWA_li"])
      ret.rightBlindspot = bool(ext_cp.vl["SWA_01"]["SWA_Infostufe_SWA_re"]) or bool(ext_cp.vl["SWA_01"]["SWA_Warnung_SWA_re"])

    ret.stockFcw = bool(ext_cp.vl["ACC_10"]["AWV2_Freigabe"])
    ret.stockAeb = bool(ext_cp.vl["ACC_10"]["ANB_Teilbremsung_Freigabe"]) or bool(ext_cp.vl["ACC_10"]["ANB_Zielbremsung_Freigabe"])

    self.acc_type = ext_cp.vl["ACC_06"]["ACC_Typ"]
    self.esp_hold_confirmation = bool(pt_cp.vl["ESP_21"]["ESP_Haltebestaetigung"])
    acc_limiter_mode = ext_cp.vl["ACC_02"]["ACC_Gesetzte_Zeitluecke"] == 0
    speed_limiter_mode = bool(pt_cp.vl["TSK_06"]["TSK_Limiter_ausgewaehlt"])

    ret.cruiseState.available = pt_cp.vl["TSK_06"]["TSK_Status"] in (2, 3, 4, 5)
    ret.cruiseState.enabled = pt_cp.vl["TSK_06"]["TSK_Status"] in (3, 4, 5)
    ret.cruiseState.speed = ext_cp.vl["ACC_02"]["ACC_Wunschgeschw_02"] * CV.KPH_TO_MS if self.CP.pcmCruise else 0
    ret.accFaulted = pt_cp.vl["TSK_06"]["TSK_Status"] in (6, 7)

    ret.leftBlinker = bool(pt_cp.vl["Blinkmodi_02"]["Comfort_Signal_Left"])
    ret.rightBlinker = bool(pt_cp.vl["Blinkmodi_02"]["Comfort_Signal_Right"])

    # Shared logic
    ret.vEgoCluster = pt_cp.vl["Kombi_01"]["KBI_angez_Geschw"] * CV.KPH_TO_MS
    self.is_metric = not pt_cp.vl["Kombi_01"]["KBI_MFA_v_Einheit_01"]

    self.parse_mlb_mqb_steering_state(ret, pt_cp)

    ret.gasPressed = pt_cp.vl["Motor_20"]["MO_Fahrpedalrohwert_01"] > 0
    ret.espActive = bool(pt_cp.vl["ESP_21"]["ESP_Eingriff"])
    ret.espDisabled = pt_cp.vl["ESP_21"]["ESP_Tastung_passiv"] != 0
    ret.seatbeltUnlatched = pt_cp.vl["Airbag_02"]["AB_Gurtschloss_FA"] != 3

    ret.standstill = ret.vEgoRaw == 0
    ret.cruiseState.standstill = self.CP.pcmCruise and self.esp_hold_confirmation
    ret.cruiseState.nonAdaptive = acc_limiter_mode or speed_limiter_mode
    if ret.cruiseState.speed > 90:
      ret.cruiseState.speed = 0

    self.eps_stock_values = pt_cp.vl["LH_EPS_03"]
    self.ldw_stock_values = cam_cp.vl["LDW_02"] if self.CP.networkLocation == NetworkLocation.fwdCamera else {}
    self.gra_stock_values = pt_cp.vl["GRA_ACC_01"]

    button_events = self.create_button_events(pt_cp, self.CCP.BUTTONS)
    # Macan(MLB) 巡航拨杆：按 SET 时 LS_01 bit16(SET)+bit17(Hoch/+) 同时置位 → 产生
    # accelCruise 事件 → selfdrived 误判 resume_pressed → vCruise>250 → resumeBlocked
    # (NO_ENTRY "Press Set to Engage") → 无法接合。同帧出现 setCruise 时过滤 accelCruise；
    # 单独按 +/-（只有 bit17/18）不受影响，功能保留。
    # Macan(MLB) 巡航拨杆：SET 与 + 是同一物理键（bit16+bit17 同置位）→ 同帧产生
    # setCruise+accelCruise。原厂语义按巡航状态分发（用户路试确认）：
    #   未激活：该键=SET（设速+接合）→ 保留 setCruise，滤 accelCruise（防 resumeBlocked）
    #   激活中：该键=+（巡航速度+1）→ 保留 accelCruise，滤 setCruise
    if any(b.type == ButtonType.setCruise for b in button_events):
      if ret.cruiseState.enabled:
        button_events = [b for b in button_events if b.type != ButtonType.setCruise]
      else:
        button_events = [b for b in button_events if b.type != ButtonType.accelCruise]
    ret.buttonEvents = button_events

    ret.lowSpeedAlert = self.update_low_speed_alert(ret.vEgo)

    self.frame += 1
    return ret, ret_sp

  def update_pq(self, pt_cp, cam_cp, ext_cp) -> tuple[structs.CarState, structs.CarStateSP]:
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # vEgo obtained from Bremse_1 vehicle speed rather than Bremse_3 wheel speeds because Bremse_3 isn't present on NSF
    ret.vEgoRaw = pt_cp.vl["Bremse_1"]["BR1_Rad_kmh"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.vEgoRaw == 0

    # Update EPS position and state info. For signed values, VW sends the sign in a separate signal.
    ret.steeringAngleDeg = pt_cp.vl["Lenkhilfe_3"]["LH3_BLW"] * (1, -1)[int(pt_cp.vl["Lenkhilfe_3"]["LH3_BLWSign"])]
    ret.steeringRateDeg = pt_cp.vl["Lenkwinkel_1"]["LW1_Lenk_Gesch"] * (1, -1)[int(pt_cp.vl["Lenkwinkel_1"]["LW1_Gesch_Sign"])]
    ret.steeringTorque = pt_cp.vl["Lenkhilfe_3"]["LH3_LM"] * (1, -1)[int(pt_cp.vl["Lenkhilfe_3"]["LH3_LMSign"])]
    ret.steeringPressed = abs(ret.steeringTorque) > self.CCP.STEER_DRIVER_ALLOWANCE
    hca_status = self.CCP.hca_status_values.get(pt_cp.vl["Lenkhilfe_2"]["LH2_Sta_HCA"])
    ret.steerFaultTemporary, ret.steerFaultPermanent = self.update_hca_state(hca_status)

    # Update gas, brakes, and gearshift.
    ret.gasPressed = pt_cp.vl["Motor_3"]["MO3_Pedalwert"] > 0
    ret.brakePressed = bool(pt_cp.vl["Motor_2"]["MO2_BLS"])
    ret.parkingBrake = bool(pt_cp.vl["Kombi_1"]["Bremsinfo"])

    # Update gear and/or clutch position data.
    if self.CP.transmissionType == TransmissionType.automatic:
      ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl["Getriebe_1"]["GE1_Wahl_Pos"], None))
    elif self.CP.transmissionType == TransmissionType.manual:
      reverse_light = bool(pt_cp.vl["Gate_Komf_1"]["GK1_Rueckfahr"])
      if reverse_light:
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive

    # Update door and trunk/hatch lid open status.
    ret.doorOpen = any([pt_cp.vl["Gate_Komf_1"]["GK1_Fa_Tuerkont"],
                        pt_cp.vl["Gate_Komf_1"]["BSK_BT_geoeffnet"],
                        pt_cp.vl["Gate_Komf_1"]["BSK_HL_geoeffnet"],
                        pt_cp.vl["Gate_Komf_1"]["BSK_HR_geoeffnet"],
                        pt_cp.vl["Gate_Komf_1"]["BSK_HD_Hauptraste"]])

    # Update seatbelt fastened status.
    ret.seatbeltUnlatched = not bool(pt_cp.vl["Airbag_1"]["Gurtschalter_Fahrer"])

    # Consume blind-spot monitoring info/warning LED states, if available.
    # Infostufe: BSM LED on, Warnung: BSM LED flashing
    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      ret.leftBlindspot = bool(ext_cp.vl["SWA_1"]["SWA_Infostufe_SWA_li"]) or bool(ext_cp.vl["SWA_1"]["SWA_Warnung_SWA_li"])
      ret.rightBlindspot = bool(ext_cp.vl["SWA_1"]["SWA_Infostufe_SWA_re"]) or bool(ext_cp.vl["SWA_1"]["SWA_Warnung_SWA_re"])

    # Consume factory LDW data relevant for factory SWA (Lane Change Assist)
    # and capture it for forwarding to the blind spot radar controller
    self.ldw_stock_values = cam_cp.vl["LDW_Status"] if self.CP.networkLocation == NetworkLocation.fwdCamera else {}

    # Stock FCW is considered active if the release bit for brake-jerk warning
    # is set. Stock AEB considered active if the partial braking or target
    # braking release bits are set.
    # Refer to VW Self Study Program 890253: Volkswagen Driver Assistance
    # Systems, chapters on Front Assist with Braking and City Emergency
    # Braking for the 2016 Passat NMS
    # TODO: deferred until we can collect data on pre-MY2016 behavior, AWV message may be shorter with fewer signals
    ret.stockFcw = False
    ret.stockAeb = False

    # Update ACC radar status.
    self.acc_type = ext_cp.vl["ACC_System"]["ACS_Typ_ACC"]
    ret.cruiseState.available = bool(pt_cp.vl["Motor_5"]["MO5_GRA_Hauptsch"])
    ret.cruiseState.enabled = pt_cp.vl["Motor_2"]["MO2_Sta_GRA"] in (1, 2)
    if self.CP.pcmCruise:
      ret.accFaulted = ext_cp.vl["ACC_GRA_Anzeige"]["ACA_StaACC"] in (6, 7)
    else:
      ret.accFaulted = pt_cp.vl["Motor_2"]["MO2_Sta_GRA"] == 3

    # Update ACC setpoint. When the setpoint reads as 255, the driver has not
    # yet established an ACC setpoint, so treat it as zero.
    ret.cruiseState.speed = ext_cp.vl["ACC_GRA_Anzeige"]["ACA_V_Wunsch"] * CV.KPH_TO_MS
    if ret.cruiseState.speed > 70:  # 255 kph in m/s == no current setpoint
      ret.cruiseState.speed = 0

    # Update button states for turn signals and ACC controls, capture all ACC button state/config for passthrough
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(300, pt_cp.vl["Gate_Komf_1"]["GK1_Blinker_li"],
                                                                            pt_cp.vl["Gate_Komf_1"]["GK1_Blinker_re"])
    button_events = self.create_button_events(pt_cp, self.CCP.BUTTONS)
    # Macan(MLB) 巡航拨杆：按 SET 时 LS_01 bit16(SET)+bit17(Hoch/+) 同时置位 → 产生
    # accelCruise 事件 → selfdrived 误判 resume_pressed → vCruise>250 → resumeBlocked
    # (NO_ENTRY "Press Set to Engage") → 无法接合。同帧出现 setCruise 时过滤 accelCruise；
    # 单独按 +/-（只有 bit17/18）不受影响，功能保留。
    if any(b.type == ButtonType.setCruise for b in button_events):
      button_events = [b for b in button_events if b.type != ButtonType.accelCruise]
    ret.buttonEvents = button_events
    self.gra_stock_values = pt_cp.vl["GRA_Neu"]

    # Additional safety checks performed in CarInterface.
    ret.espDisabled = bool(pt_cp.vl["Bremse_1"]["BR1_ESPASR_passive"])

    ret.lowSpeedAlert = self.update_low_speed_alert(ret.vEgo)

    self.frame += 1
    return ret, ret_sp

  def update_meb(self, pt_cp, cam_cp, ext_cp) -> tuple[structs.CarState, structs.CarStateSP]:
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    self.parse_wheel_speeds(ret,
      pt_cp.vl["ESC_51"]["VL_Radgeschw"],
      pt_cp.vl["ESC_51"]["VR_Radgeschw"],
      pt_cp.vl["ESC_51"]["HL_Radgeschw"],
      pt_cp.vl["ESC_51"]["HR_Radgeschw"],
    )
    ret.standstill = ret.vEgoRaw == 0

    # Update EPS position and state info. For signed values, VW sends the sign in a separate signal.
    ret.steeringAngleDeg = pt_cp.vl["LWI_01"]["LWI_Lenkradwinkel"] * (1, -1)[int(pt_cp.vl["LWI_01"]["LWI_VZ_Lenkradwinkel"])]
    ret.steeringRateDeg = pt_cp.vl["LWI_01"]["LWI_Lenkradw_Geschw"] * (1, -1)[int(pt_cp.vl["LWI_01"]["LWI_VZ_Lenkradw_Geschw"])]
    ret.steeringTorque = pt_cp.vl["LH_EPS_03"]["EPS_Lenkmoment"] * (1, -1)[int(pt_cp.vl["LH_EPS_03"]["EPS_VZ_Lenkmoment"])]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.CCP.STEER_DRIVER_ALLOWANCE, 5)
    self.curvature_meas = -pt_cp.vl["QFK_01"]["Curvature"] * (1, -1)[int(pt_cp.vl["QFK_01"]["Curvature_VZ"])]
    ret.yawRate = -pt_cp.vl["ESC_50"]["Yaw_Rate"] * (1, -1)[int(pt_cp.vl["ESC_50"]["Yaw_Rate_Sign"])] * CV.DEG_TO_RAD

    if self.CP.flags & VolkswagenFlags.ALT_GEAR:
      ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl["Gateway_73"]["GE_Fahrstufe"], None))
    else:
      ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl["Getriebe_11"]["GE_Fahrstufe"], None))
    in_drive = ret.gearShifter == GearShifter.drive

    hca_status = self.CCP.hca_status_values.get(pt_cp.vl["QFK_01"]["LatCon_HCA_Status"])
    ret.steerFaultTemporary, ret.steerFaultPermanent = self.update_hca_state(hca_status, in_drive)

    ret.carFaultedNonCritical = cam_cp.vl["EA_01"]["EA_Funktionsstatus"] in (3, 4, 5, 6)

    ret.gasPressed = pt_cp.vl["Motor_51"]["Accel_Pedal_Pressure"] > 0
    ret.brakePressed = bool(pt_cp.vl["Motor_14"]["MO_Fahrer_bremst"])
    ret.parkingBrake = pt_cp.vl["ESC_50"]["EPB_Status"] in (1, 4)  # EPB closing or closed
    ret.seatbeltUnlatched = pt_cp.vl["Airbag_02"]["AB_Gurtschloss_FA"] != 3
    doors = pt_cp.vl["ZV_02"] if bool(pt_cp.vl["Gateway_72"]["ZV_02_alt"]) else pt_cp.vl["Gateway_72"]
    ret.doorOpen = any([doors["ZV_FT_offen"],
                        doors["ZV_BT_offen"],
                        doors["ZV_HFS_offen"],
                        doors["ZV_HBFS_offen"],
                        doors["ZV_HD_offen"]])
    ret.espDisabled = bool(pt_cp.vl["ESP_21"]["ESP_Tastung_passiv"])
    ret.espActive = bool(pt_cp.vl["ESP_21"]["ESP_Eingriff"])

    self.acc_type = ext_cp.vl["ACC_18"]["ACC_Typ"]
    self.esp_standstill = bool(pt_cp.vl["ESC_50"]["Standstill"])
    if self.CP.flags & VolkswagenFlags.MEB_GEN2:
      self.esp_hold_confirmation = pt_cp.vl["VMM_02"]["HMS_Status"] == 1
    else:
      self.esp_hold_confirmation = self.esp_standstill
    self.travel_assist_available = bool(cam_cp.vl["TA_01"]["Travel_Assist_Available"])
    ret.stockFcw = bool(ext_cp.vl["AWV_03"]["FCW_Active"])
    ret.stockAeb = bool(ext_cp.vl["AWV_03"]["AEB_Active"])

    ret.cruiseState.available = pt_cp.vl["Motor_51"]["TSK_Status"] in (2, 3, 4, 5)
    ret.cruiseState.enabled = pt_cp.vl["Motor_51"]["TSK_Status"] in (3, 4, 5)
    ret.cruiseState.nonAdaptive = bool(pt_cp.vl["Motor_51"]["TSK_Limiter_ausgewaehlt"])

    tsk_faulted = pt_cp.vl["Motor_51"]["TSK_Status"] in (6, 7)
    engine_off = pt_cp.vl["Motor_54"]["Engine_On"] == 0
    long_control_inhibit = pt_cp.vl["VMM_02"]["Long_Control_Inhibit"] == 2
    ret.accFaulted = (self.update_acc_fault(tsk_faulted, engine_off, long_control_inhibit) or
                      ext_cp.vl["AWV_03"]["AWV_Unavailable"] == 1)  # AEB unavailable (i.e. radar covered)

    # TSK winds braking down through brake_only after driver brakes at low speeds. Requesting drive-off in this
    # state can fault TSK, and stock refuses to engage here as well, so block entry until it clears.
    # Secondly, after harshly braking, long control is temporarily inhibited (ignored as a fault above)
    ret.carNotReady = pt_cp.vl["Motor_51"]["TSK_Status"] == 5 or long_control_inhibit

    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(240, pt_cp.vl["SMLS_01"]["BH_Blinker_li"],
                                                                            pt_cp.vl["SMLS_01"]["BH_Blinker_re"])

    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      bsm_cp = pt_cp if self.CP.flags & VolkswagenFlags.MEB_GEN2 else ext_cp
      ret.leftBlindspot = (bool(bsm_cp.vl["MEB_Side_Assist_01"]["Blind_Spot_Info_Driver"]) or
                           bool(bsm_cp.vl["MEB_Side_Assist_01"]["Blind_Spot_Warn_Driver"]))
      ret.rightBlindspot = (bool(bsm_cp.vl["MEB_Side_Assist_01"]["Blind_Spot_Info_Passenger"]) or
                            bool(bsm_cp.vl["MEB_Side_Assist_01"]["Blind_Spot_Warn_Passenger"]))

    self.eps_stock_values = pt_cp.vl["LH_EPS_03"]
    self.ldw_stock_values = cam_cp.vl["LDW_02"] if self.CP.networkLocation == NetworkLocation.fwdCamera else {}
    self.gra_stock_values = pt_cp.vl["GRA_ACC_01"]
    self.klr_stock_values = pt_cp.vl["KLR_01"] if self.CP.flags & VolkswagenFlags.STOCK_KLR_PRESENT else {}

    button_events = self.create_button_events(pt_cp, self.CCP.BUTTONS)
    # Macan(MLB) 巡航拨杆：按 SET 时 LS_01 bit16(SET)+bit17(Hoch/+) 同时置位 → 产生
    # accelCruise 事件 → selfdrived 误判 resume_pressed → vCruise>250 → resumeBlocked
    # (NO_ENTRY "Press Set to Engage") → 无法接合。同帧出现 setCruise 时过滤 accelCruise；
    # 单独按 +/-（只有 bit17/18）不受影响，功能保留。
    if any(b.type == ButtonType.setCruise for b in button_events):
      button_events = [b for b in button_events if b.type != ButtonType.accelCruise]
    ret.buttonEvents = button_events
    ret.lowSpeedAlert = self.update_low_speed_alert(ret.vEgo)

    self.frame += 1
    return ret, ret_sp

  def update_mlb(self, pt_cp, cam_cp, ext_cp, alt_cp) -> tuple[structs.CarState, structs.CarStateSP]:
    ret = structs.CarState()
    # 原厂 ESP 纵向加速度（ESP_02@257 ESP_Laengsbeschl 24|10 scale0.03125 offset-16）——坡度补偿 v2 原厂主源
    try:
      self.esp_laengsbeschl = pt_cp.vl["ESP_02"]["ESP_Laengsbeschl"]
    except Exception:
      pass
    ret_sp = structs.CarStateSP()

    self.parse_wheel_speeds(ret,
      pt_cp.vl["ESP_03"]["ESP_VL_Radgeschw"],
      pt_cp.vl["ESP_03"]["ESP_VR_Radgeschw"],
      pt_cp.vl["ESP_03"]["ESP_HL_Radgeschw"],
      pt_cp.vl["ESP_03"]["ESP_HR_Radgeschw"],
    )

    # 点火初期（onroad 启动后 25s 内）不采信踏板信号：005e/005f 点火初期 ECU 踏板信号
    # 间歇性毛刺（005e=190尖峰0.1s、005f=16→39爬升19s；0058/0060/0061=干净）→ gasPressed
    # 误报 → stop_and_go.py:92 阻断 SnG 起步代发 → 用户"起步被压制"感。点火初期 OP 未启用
    # （cruiseOn=0）时 gasPressed 无控制意义，窗口抑制零风险（2026-08-26 四段数据实锤）。
    if self.frame > 2500:
      ret.gasPressed = pt_cp.vl["Motor_03"]["MO_Fahrpedalrohwert_01"] > 0
    else:
      ret.gasPressed = False
    # 踏板位置（单位%，MO_Fahrpedalrohwert_01 x0.4）：原厂超驰确认阈值约5-8%（00000002 实测
    # 1781.279 st=4 时踏板5.6%、2043.582 时7.6%），carcontroller 用它替代 gasPressed(>0) 判定超驰，
    # 消除「OP 在踏板1.2%就切 st=4 vs 原厂未确认超驰」矛盾窗口（00000056 682.109 st6 实锤）。
    self.pedal_value = pt_cp.vl["Motor_03"]["MO_Fahrpedalrohwert_01"]
    ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(alt_cp.vl["Getriebe_03"]["GE_Waehlhebel"], None))

    # TODO: We don't have a true mainswitch state yet, might need stateful tracking on LS_01 if momentary-press is a thing
    # TSK_04.TSK_Status_GRA_ACC_02 0 = not engaged, 1 = engaged, 2 = engaged with driver accel override, 3 = fault

    #ret.cruiseState.available = alt_cp.vl["TSK_04"]["TSK_Status_GRA_ACC_02"] in (0, 1, 2)
    #ret.cruiseState.available = alt_cp.vl["TSK_04"]["TSK_Status_GRA_ACC_02"] in (1, 2)
    ret.cruiseState.available = bool(pt_cp.vl["LS_01"]["LS_Hauptschalter"])
    ret.cruiseState.enabled = alt_cp.vl["TSK_04"]["TSK_Status_GRA_ACC_02"] in (1, 2)
    ret.accFaulted = alt_cp.vl["TSK_04"]["TSK_Status_GRA_ACC_02"] == 3
    # 原厂 ACC_05 状态（bus2 雷达域 src=2）：OP 激活期间若原厂已撤力矩/退出（st∉(3,4)），
    # OP 必须同步降级，否则「OP st=3 + 原厂已退出」矛盾窗口会让 ECU 写 DTC 锁死 ACC
    # （00000033 seg0: 309.68s 原厂 Mom146→0、309.86s st3→2，OP 仍 st=3 → 310.19s accFaulted）。
    # 正常激活时原厂 src=2 st=3（287-307s 实测一致），仅原厂退出时触发降级。
    self.acc05_stock_status = int(cam_cp.vl["ACC_05"]["ACC_Status_ACC"])
    # 原厂 ACC_05 减速/停车意图（bus2 雷达域 src=2）：00000037/00000038 根因修复——
    # OP 代发加速请求与原厂雷达自身减速/停车请求矛盾 1.3~5s → 雷达自检失败报 st=6 →
    # ECU 写 DTC 锁死 ACC。OP 激活期间若原厂在请求减速（ACC_Verz_anf<0）或停车
    # （ACC_Anhalten=1），carcontroller 仲裁逻辑将禁止 OP 正加速，只能比原厂保守。
    self.acc05_stock_verz = float(cam_cp.vl["ACC_05"]["ACC_Verz_anf"])
    # 原厂 axG（ACC_ax_Getriebe 48|9 0.024 -2.016）：超驰透传用（2026-08-29 4e/4f
    # 38窗口3299帧验证：超驰时OP axG矛盾62%→透传原厂后0矛盾，消除执行反馈st6根因）。
    self.acc05_stock_axg = float(cam_cp.vl["ACC_05"]["ACC_ax_Getriebe"])
    # 原厂力矩请求（ACC_Momentenanforderung，10bit 0-1021）：00000038 实锤——雷达的减速意图
    # 有两种表达：verz<0/anh=1（停车请求）与 mom 下降/归零（撤动力）。00000038@688.4s 雷达
    # mom 114→26→0 持续撤力，OP 无视继续拉 92→152 猛加速 → 雷达自检失败 st=6 → DTC 锁死。
    # 723f0b8f 只仲裁 verz/anh 拦不住该场景；此处透传 mom 供 carcontroller 做撤力仲裁。
    self.acc05_stock_mom = float(cam_cp.vl["ACC_05"]["ACC_Momentenanforderung"])
    self.acc05_stock_anhalten = bool(cam_cp.vl["ACC_05"]["ACC_Anhalten"])
    self.acc05_stock_loes = bool(cam_cp.vl["ACC_05"]["ACC_Loeseanforderung"])
    # 原厂 ACC_05 是否请求 ESP 介入（ACC_Beeinflussung_ESP，bus2 雷达域 src=2）：
    # 0000003f 实锤——原厂跟停（Verz=-2/Anh=1）全程 ESP=0（靠1挡怠速拖滞）；
    # OP 旧逻辑在仲裁把 accel 压到 stock_verz(-2) 后误触发 accel<-1 的 ESP 条件
    # → OP 代发 ESP=1 与原厂 ESP=0 矛盾（白耗液压预充，存在雷达 st6 锁死隐患）。
    # 修复：透传原厂 ESP 位，完全复刻原厂行为。
    self.acc05_stock_esp = bool(cam_cp.vl["ACC_05"]["ACC_Beeinflussung_ESP"])
    # 原厂 ACC_05 力矩/减速通道许可（ACC_Freigabe_Momentenanf / ACC_Freigabe_Verzanf）：
    # 00000041 seg7 实锤——原厂撤力（mom 118→0）后切 FV=1 减速通道（verz 缓降到 -0.06），
    # 旧仲裁只盯 verz<-0.15（从未触发），OP 继续发 FM=1 力矩 → 方向性矛盾 → 雷达 st6 →
    # TSK_04 st02 1→0 → controlsMismatch。透传通道位供 carcontroller 做「撤力跟随」。
    self.acc05_stock_fm = bool(cam_cp.vl["ACC_05"]["ACC_Freigabe_Momentenanf"])
    self.acc05_stock_fv = bool(cam_cp.vl["ACC_05"]["ACC_Freigabe_Verzanf"])
    # TSK_04 的 ACC 状态（bus1 发动机ECU）：0=not engaged/1=engaged/2=engaged with driver
    # accel override/3=fault——原厂确认驾驶员超驰的二值信号（比 ACC_05 st=4 早约40ms，
    # 无踏板阈值浮动）。方案B 作诊断字段（透传已由 gasPressed 覆盖，st 由镜像跟随）。
    self.stock_tsk_gra = int(alt_cp.vl["TSK_04"]["TSK_Status_GRA_ACC_02"])
    # 原厂 ACC_02 目标车显示字段（bus2 雷达域 src=2）：OP 代发 ACC_02 到 bus0 时若
    # ACC_Abstandsindex/ACC_Relevantes_Objekt 恒 0，仪表盘永远显示「无目标」——
    # 即使 OP/雷达已捕捉到前车也不显示车距图标/三档距离（00000037/38 路试反馈）。
    # 修复：透传原厂雷达的目标车距离/目标存在，驱动仪表 ACC 车距显示。
    self.stock_lead_distance = int(ext_cp.vl["ACC_02"]["ACC_Abstandsindex"])
    self.stock_lead_object = int(ext_cp.vl["ACC_02"]["ACC_Relevantes_Objekt"])
    # 原厂 ACC_02 的 HUD 跟车主状态（ACC_Status_Prim_Anz，22|2，bus2 雷达域 src=2）：
    # OP 代发 ACC_02 时透传原厂值——旧逻辑重算(1 if acc_hud_status==3 else 0)在踩油门时
    # acc_hud_status 被推成4(超驰)→发0，而原厂 st=3(激活跟车)发1 → ACC_02 状态矛盾
    # → 原厂检测"HUD状态报文被改写"→ACC自检失败 st=6（00000053 seg6/7 实锤，2026-08-22）。
    self.stock_prim_anz = int(ext_cp.vl["ACC_02"]["ACC_Status_Prim_Anz"])
    # 原厂 ACC_02 其余 HUD 状态字段（bus2 雷达域 src=2）：OP 代发 ACC_02 时透传，避免
    # 重算/默认0 ≠ 原厂 → ACC_02 状态矛盾 → st=6（00000053 seg0/6/7 实锤，2026-08-22）：
    # - ACC_Status_Anzeige(61|3)：原厂激活=3/故障=6，旧逻辑用 acc_hud_status 重算（踩油门=4）
    # - ACC_Texte_Primaeranz(48|7)：原厂故障时=1（故障文本），OP 默认0 丢失
    # - ACC_Display_Prio(44|2)：原厂按 ab 判定 2/3，OP 按视觉 lead_obj → 相反
    self.stock_status_anzeige = int(ext_cp.vl["ACC_02"]["ACC_Status_Anzeige"])
    self.stock_texte_prim = int(ext_cp.vl["ACC_02"]["ACC_Texte_Primaeranz"])
    self.stock_display_prio = int(ext_cp.vl["ACC_02"]["ACC_Display_Prio"])
    self.stock_wunschgeschw = float(ext_cp.vl["ACC_02"]["ACC_Wunschgeschw_02"])
    # ACC_04 显示字段透传（00000053 seg6 实锤，2026-08-22）：OP 代发 ACC_04 用"正常模板"
    # +acc_control 映射，踩油门时 acc_control=4→texte=3 而原厂 st=3→texte=8；原厂故障时
    # texte=0/Charisma_Status=2 而 OP 模板=2/1 → 显示矛盾。透传原厂值消除（同 ACC_02 模式）。
    self.stock_acc04_texte_zusatz = int(ext_cp.vl["ACC_04"]["ACC_Texte_Zusatzanz"])
    self.stock_acc04_charisma_status = int(ext_cp.vl["ACC_04"]["ACC_Charisma_Status"])

    # 原厂 ACC_04 目标车速度（km/h）：OP 代发 ACC_04 时透传，仪表显示目标车速度
    self.stock_lead_speed_kph = float(ext_cp.vl["ACC_04"]["ACC_Geschw_Zielfahrzeug"]) if self.CP.openpilotLongitudinalControl else 327.36
    ret.cruiseState.speed = ext_cp.vl["ACC_02"]["ACC_Wunschgeschw_02"] * CV.KPH_TO_MS
    # 无设定值哨兵（ACC_Wunschgeschw_02 1023→327.36 kph=无显示）：与 MQB/MEB 一致清零，
    # 供 OP 融合模式（OP 纵向读取原厂 Wunschgeschw 作巡航速度）正确识别"无设定"。
    if ret.cruiseState.speed > 90:
      ret.cruiseState.speed = 0

    self.parse_mlb_mqb_steering_state(ret, pt_cp)

    brake_pedal_pressed = bool(pt_cp.vl["Motor_03"]["MO_Fahrer_bremst"])
    brake_pressure_detected = bool(pt_cp.vl["ESP_05"]["ESP_Fahrer_bremst"])
    # 轻踩刹车检测（00000033 实锤）：MO_BLS(34|1 制动灯开关) 轻踩即亮（309.737s 变1），
    # 而 MO_Fahrer_bremst/ESP_Fahrer_bremst 在 ESP_Bremsdruck<1.8bar 时仍=0 → OP 漏检
    # 轻踩刹车 → 保持 st=3 → 「刹车+ACC激活」矛盾窗口 → ECU 写 DTC 锁死 ACC/PAS。
    # BLS 为物理踏板开关，ACC 自动制动（ECD_Bremslicht 点灯）不触发，可安全区分驾驶员介入。
    brake_light_switch = bool(pt_cp.vl["Motor_03"]["MO_BLS"])
    ret.brakePressed = brake_pedal_pressed or brake_pressure_detected or brake_light_switch
    ret.parkingBrake = bool(pt_cp.vl["Kombi_01"]["KBI_Handbremse"])
    ret.espDisabled = pt_cp.vl["ESP_01"]["ESP_Tastung_passiv"] != 0

    ret.leftBlinker = bool(pt_cp.vl["BCM"]["BLINKER_LEFT"])
    ret.rightBlinker = bool(pt_cp.vl["BCM"]["BLINKER_RIGHT"])

    ret.seatbeltUnlatched = bool(pt_cp.vl["Airbag_01"]["AB_Gurtwarn_VF"])
    ret.doorOpen = any([alt_cp.vl["Gateway_05"]["FT_Tuer_geoeffnet"],
                        alt_cp.vl["Gateway_05"]["BT_Tuer_geoeffnet"],
                        alt_cp.vl["Gateway_05"]["HL_Tuer_geoeffnet"],
                        alt_cp.vl["Gateway_05"]["HR_Tuer_geoeffnet"]])

    # Consume blind-spot monitoring info/warning LED states, if available.
    # Infostufe: BSM LED on, Warnung: BSM LED flashing
    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      ret.leftBlindspot = bool(ext_cp.vl["SWA_01"]["SWA_Infostufe_SWA_li"]) or bool(ext_cp.vl["SWA_01"]["SWA_Warnung_SWA_li"])
      ret.rightBlindspot = bool(ext_cp.vl["SWA_01"]["SWA_Infostufe_SWA_re"]) or bool(ext_cp.vl["SWA_01"]["SWA_Warnung_SWA_re"])

    self.ldw_stock_values = cam_cp.vl["LDW_02"] if self.CP.networkLocation == NetworkLocation.fwdCamera else {}
    # 2026-09-13 (macan-long-0913): LS_01 从 bus1（alt，物理拨杆源）读取。relay 断开后
    # bus0->bus2 不硬件转发，OP 从 bus1 复制物理拨杆帧并转发到 bus2（carcontroller 代发）。
    # 单一权威源（bus1），避免 bus2 上原厂/OP 混叠（st=6 根因）。
    self.gra_stock_values = alt_cp.vl["LS_01"] if (self.CP.flags & VolkswagenFlags.MLB) else pt_cp.vl["LS_01"]

    # 车距键消费：LS_Verstellung_Zeitluecke(20|2) 非 0 时是"按下"，边沿触发 ±1 档。
    # 值 1=减小（-）、值 2=增大（+）——方向如路试不符可对调。OP 代发 ACC_02 时
    # 通过 CS.stock_zeitluecke 驱动仪表 1-4 格显示（原厂默认 ZL=4 → 3 格）。
    zl_key = pt_cp.vl["LS_01"]["LS_Verstellung_Zeitluecke"]
    zl_edge = zl_key != 0 and self.zeitluecke_key_last == 0
    if zl_edge:
      if zl_key == 1:
        self.stock_zeitluecke = max(1, self.stock_zeitluecke - 1)
      elif zl_key == 2:
        self.stock_zeitluecke = min(4, self.stock_zeitluecke + 1)
    self.zeitluecke_key_last = zl_key

    # 原厂档位真值纠偏（2026-11-18，route 00000031 实测）：ACC_02 的
    # ACC_Gesetzte_Zeitluecke(37|3) 只在原厂 ACC 上电/激活（ACC_Status_ACC ∈ 2/3/4）
    # 时才采信。ACC 关闭时（st=0、ACC_Anzeige_Zeitluecke=0）原厂会自己把该值回落成 3
    # ——CAN 满速无中断、也没有按键——若无条件采信，会把司机刚设的 4 格改回 3，
    # 下一次按「−」就直接掉到 2（实测 278.2s：期望 4→3，实际 3→2）。
    # 按键帧不覆盖：原厂帧比按键晚约 50ms，同一帧覆盖会造成 4→3→4 抖动。
    if not zl_edge and self.acc05_stock_status in (2, 3, 4):
      try:
        _zl_stock = int(cam_cp.vl["ACC_02"]["ACC_Gesetzte_Zeitluecke"])
      except (KeyError, IndexError):
        _zl_stock = 0
      if 1 <= _zl_stock <= 4:
        self.stock_zeitluecke = _zl_stock

    # 档位真值外发（2026-11-22）：selfdrived 要把原厂跟车档映射成驾驶风格，但它拿不到
    # 这个值——CarState 是 capnp 消息，没有 stock_zeitluecke 字段；而 Params 的 key 表
    # 编译进 C++ 扩展（设备上没有 scons，新增 key 要重刷固件）。所以直接写 1/0 文本文件，
    # 内容格式与 Params 一致，selfdrived 读同一个文件。只在值变化时写，100Hz 下零开销。
    # 写的是上面自跟踪 + 真值纠偏之后的**合并结果**，不是原始 ACC_02（那会在 ACC 下电时
    # 回落成 3，把司机刚设的 4 格冲掉）。
    # 只在原厂 ACC 上电（st 2/3/4）或真按了键时外发：ACC 下电时原厂会把档位回落成 3，
    # 那不是真值，别让它把 selfdrived 的风格带偏。
    if (zl_edge or self.acc05_stock_status in (2, 3, 4)) and self.stock_zeitluecke != self._zl_published:
      self._zl_published = self.stock_zeitluecke
      try:
        with open("/data/params/d/MacanStockGap", "w") as _f:
          _f.write(str(self.stock_zeitluecke))
      except OSError:
        pass

    button_events = self.create_button_events(pt_cp, self.CCP.BUTTONS)
    # Macan(MLB) 巡航拨杆：按 SET 时 LS_01 bit16(SET)+bit17(Hoch/+) 同时置位
    # （route 00000004--915ebf086f seg6 实测：严格同帧置位/清零）→ 产生 accelCruise 事件
    # → selfdrived 误判 resume_pressed → vCruise>250 → resumeBlocked (NO_ENTRY "Press Set to Engage")
    # → 无法接合。过滤条件：同帧出现 setCruise 或 LS_Tip_Setzen 当前按下（防个别帧 bit17 先置位）；
    # 单独按 +/-（只有 bit17/18，bit16=0）不受影响，功能保留。
    if any(b.type == ButtonType.setCruise for b in button_events) or pt_cp.vl["LS_01"]["LS_Tip_Setzen"]:
      button_events = [b for b in button_events if b.type != ButtonType.accelCruise]
    # 车距键不再手工补发 buttonEvents（2026-11-16 route 00000020 seg0 实锤）：
    # 2026-08-13 加这段时 BUTTONS 还指向 GRA_Neu.GRA_Zeitluecke（值3），LS_01 的
    # LS_Verstellung_Zeitluecke 没人接。现在 values.py 的 MLB BUTTONS 已经同时映射
    # 值1→gapAdjustCruise、值2→altButton2，create_button_events 会正常产生事件——
    # 这段补发就变成了**同一按键每按一次发两个事件**（qlog 实测同帧两条
    # gapAdjustCruise/altButton2，pressed=True 各两份）。
    # 后果：selfdrived 的 _zeitluecke 一按跳 2 格，而 carstate.stock_zeitluecke
    # （仪表格数）只走 1 格 → 「仪表 3 格=标准、comma 却是激进」这类错位，
    # 实测 seg0 14.7–30.3s 风格在 Aggressive/Normal/Relaxed 之间反复跳。
    # stock_zeitluecke 的自跟踪（上面 zl_key 段）与仪表显示保持不变。
    ret.buttonEvents = button_events

    ret.cruiseState.standstill = self.CP.pcmCruise and self.esp_hold_confirmation
    ret.standstill = ret.vEgoRaw == 0

    self.frame += 1
    return ret, ret_sp

  def update_low_speed_alert(self, v_ego: float) -> bool:
    # Low speed steer alert hysteresis logic
    if (self.CP.minSteerSpeed - 1e-3) > CarControllerParams.DEFAULT_MIN_STEER_SPEED and v_ego < (self.CP.minSteerSpeed + 1.):
      self.low_speed_alert = True
    elif v_ego > (self.CP.minSteerSpeed + 2.):
      self.low_speed_alert = False
    return self.low_speed_alert

  def parse_mlb_mqb_steering_state(self, ret, pt_cp):
    ret.steeringAngleDeg = pt_cp.vl["LWI_01"]["LWI_Lenkradwinkel"] * (1, -1)[int(pt_cp.vl["LWI_01"]["LWI_VZ_Lenkradwinkel"])]
    ret.steeringRateDeg = pt_cp.vl["LWI_01"]["LWI_Lenkradw_Geschw"] * (1, -1)[int(pt_cp.vl["LWI_01"]["LWI_VZ_Lenkradw_Geschw"])]
    ret.steeringTorque = pt_cp.vl["LH_EPS_03"]["EPS_Lenkmoment"] * (1, -1)[int(pt_cp.vl["LH_EPS_03"]["EPS_VZ_Lenkmoment"])]
    ret.steeringPressed = abs(ret.steeringTorque) > self.CCP.STEER_DRIVER_ALLOWANCE

    hca_status = self.CCP.hca_status_values.get(pt_cp.vl["LH_EPS_03"]["EPS_HCA_Status"])
    ret.steerFaultTemporary, ret.steerFaultPermanent = self.update_hca_state(hca_status)

  def update_hca_state(self, hca_status, in_drive=True):
    # Treat FAULT as temporary for worst likely EPS recovery time, for cars without factory Lane Assist
    # DISABLED means the EPS hasn't been configured to support Lane Assist
    self.eps_init_complete = self.eps_init_complete or (hca_status in ("DISABLED", "READY", "ACTIVE") or self.frame > 600)
    perm_fault = in_drive and hca_status == "DISABLED" or (self.eps_init_complete and hca_status == "FAULT")
    temp_fault = in_drive and hca_status in ("REJECTED", "PREEMPTED") or not self.eps_init_complete
    return temp_fault, perm_fault

  def update_acc_fault(self, acc_fault, engine_off, long_inhibit, recovery_frames=10):
    # TSK temporarily faults when car is "off" (no power steering), and shortly after driver harshly brakes.
    # Both conditions rise with or slightly before TSK fault, and the fault trails the conditions clearing by under 100 ms
    if engine_off or long_inhibit:
      self.tsk_recovery_timer = self.frame
    return acc_fault and self.frame - self.tsk_recovery_timer >= recovery_frames

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    if CP.flags & VolkswagenFlags.PQ:
      return CarState.get_can_parsers_pq(CP)
    elif CP.flags & VolkswagenFlags.MEB:
      return CarState.get_can_parsers_meb(CP)

    # manually configure some optional and variable-rate/edge-triggered messages
    pt_messages, cam_messages, alt_messages = [], [], []

    if not CP.flags & VolkswagenFlags.MLB:
      pt_messages += [
        ("Blinkmodi_02", 1)  # From J519 BCM (sent at 1Hz when no lights active, 50Hz when active)
      ]
    if CP.flags & VolkswagenFlags.MLB:
      # 2026-08-28: 原厂 ACC_05 在 bus2（雷达域 src=2）。acc05_stock_*（st/loes/verz/mom/
      # anh/fv/fm/esp）是 carcontroller 仲裁与同步降级的依据，必须读到原厂真实帧——
      # 此前 ext_cp 读不到（fwdCamera→bus0 无 ACC_05 / 或读到 OP 自己代发帧），
      # 同步检查形同虚设 → OP 单方面代发 st=4 与原厂 st=0 矛盾 → 仪表报 ACC/PAS
      # 需要服务（62-26 段实锤，2026-08-28）。固定从 bus2（cam_cp）读原厂帧。
      cam_messages += [
        ("ACC_05", 100),
        # ACC_02 carries ACC_Gesetzte_Zeitluecke (37|3), the bars the car itself
        # reports. Read on bus2 like ACC_05, and only used to keep the tracked
        # counter honest while the stock ACC is powered (see update_mlb).
        ("ACC_02", 16),
      ]
    if CP.flags & VolkswagenFlags.STOCK_HCA_PRESENT:
      cam_messages += [
        ("HCA_01", 1),  # From R242 Driver assistance camera, 50Hz if steering/1Hz if not
      ]
    if CP.flags & VolkswagenFlags.MLB:
      # 2026-09-13 (macan-long-0913): 物理巡航拨杆 LS_01 从 bus1（alt）读取。relay 断开后
      # bus0->bus2 不再硬件转发 LS_01，由 OP 从 bus1 复制转发到 bus2（原厂 ACC 雷达侧）——
      # 消除 bus2 上原厂信号与 OP 代发信号双源冲突（st=6 根因之一）。
      alt_messages += [
        ("LS_01", 10),  # 原厂物理巡航拨杆（bus1），10Hz
      ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).cam),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], alt_messages, CanBus(CP).alt),
    }

  @staticmethod
  def get_can_parsers_pq(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).cam),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).alt),
    }

  @staticmethod
  def get_can_parsers_meb(CP):
    pt_messages = [
      # frequency changes too much for the CANParser to figure out
      ("Blinkmodi_02", 1),  # From J519 BCM (sent at 1Hz when no lights active, 50Hz when active)
      ("SMLS_01", 1),       # From Stalk Controls
    ]
    if CP.networkLocation == NetworkLocation.fwdCamera:
      pt_messages.append(("AWV_03", 1)) # Front Collision Detection (1 Hz when inactive, 50 Hz when active)

    cam_messages = []
    if CP.networkLocation == NetworkLocation.gateway:
      cam_messages.append(("AWV_03", 1)) # Front Collision Detection (1 Hz when inactive, 50 Hz when active)
    CarStateExt.get_parser(cam_messages)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).cam),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).alt),
    }
