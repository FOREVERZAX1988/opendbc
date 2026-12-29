#ifndef SAFETY_MODES_MAZDA_H
#define SAFETY_MODES_MAZDA_H

// Mazda. Without param bits this is the stock-longitudinal torque mode. The opt-in parts each live in
// their own file and run only under their bit (mazda_common.h lists the bits):
//   mazda_angle.h     MAZDA_PARAM_ANGLE        a modified EPS that takes angle frames
//   mazda_teardown.h  MAZDA_PARAM_LONG         longitudinal with the radar silenced over UDS
//   mazda_race.h      MAZDA_PARAM_RADAR_RACE   longitudinal with the radar kept on (the panda's race.h)
// For a safety review start with SAFETY.md at the repo root.
#include "opendbc/safety/modes/mazda_common.h"
#include "opendbc/safety/modes/mazda_angle.h"
#include "opendbc/safety/modes/mazda_teardown.h"
#include "opendbc/safety/modes/mazda_race.h"

// Physical TJA button, DBC start bit 11 (byte 1, bit 3); trims without the button hold it low.
#define MAZDA_TJA_BUTTON_BIT 11U
// MRCC ON intent (MODE_Y), DBC start bit 13; the KE's OFF button sets only MODE_X.
#define MAZDA_MODE_Y_BIT 13U
// ENGINE_DATA PEDAL_GAS (raw 0-4095) is a press above MAZDA_GAS_PRESSED_ON and stays one down to
// MAZDA_GAS_PRESSED_HOLD, as GAS_PRESSED_ON/HOLD in opendbc/car/mazda/values.py. A foot resting on
// the pedal reads 4-20 and does not move the car; the lightest press that did read 52-84.
#define MAZDA_GAS_PRESSED_ON 32U
#define MAZDA_GAS_PRESSED_HOLD 16U

static bool mazda_mrcc_off_msg_valid(const CANPacket_t *msg) {
  // Exact active-low MRCC master tap. CTR occupies the variable bits in byte 3;
  // all other buttons and payload bits remain pinned. The TX whitelist pins the length.
  return (msg->data[0] == 0x00U) &&
         (msg->data[1] == 0x81U) && (msg->data[2] == 0xfeU) &&
         ((msg->data[3] & 0xc3U) == 0xc0U) && (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) && (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

// The tire DIDs the vehicle page reads: 0x2A05-0x2A08 pressure, 0x2A0A-0x2A0D air temperature.
static bool mazda_tpms_did_ok(uint8_t did) {
  return (((did >= 0x05U) && (did <= 0x08U)) || ((did >= 0x0AU) && (did <= 0x0DU)));
}

// One ReadDataByIdentifier for a tire DID, as a single ISO-TP frame with zero padding, under MAZDA_PARAM_TPMS.
static bool mazda_tpms_read_ok(const CANPacket_t *msg) {
  return safety_setup.mazda_tpms && (msg->data[0] == 0x03U) && (msg->data[1] == 0x22U) && (msg->data[2] == 0x2AU) &&
         mazda_tpms_did_ok(msg->data[3]) && (msg->data[4] == 0x00U) && (msg->data[5] == 0x00U) &&
         (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

// track msgs coming from OP so that we know what CAM msgs to drop and what to forward
static void mazda_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    // sample speed: scale by 0.01 to get kph. Also the speed carstate's eps_speed and the angle
    // limits read, and the EPS's own speed source.
    uint32_t speed = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = speed > 10U;  // moving when speed > 0.1 kph
    UPDATE_VEHICLE_SPEED((float)speed * 0.01f * KPH_TO_MS);
  }

  if (msg_matches(msg, MAZDA_STEER_TORQUE, MAZDA_MAIN)) {
    int torque_driver_new = (int)msg->data[0] - 127;
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off. Under the radar teardown the
  // radar's CRZ_CTRL is gone and PEDALS carries cruise (mazda_teardown_rx).
  if (!safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN)) {
    bool cruise_engaged = GET_BIT(msg, MAZDA_CRZ_CTRL_ACTIVE_BIT);
    pcm_cruise_check(cruise_engaged);
    // With the TJA button owning lateral, MRCC no longer drives the MADS main edge: its
    // falling edge would exit the panda's lateral while the software's MADS stays on.
    if (!safety_setup.mazda_tja_button) {
      safety.acc_main_on = GET_BIT(msg, 17U);
    }
  }

  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // TJA-declared cars keep their own lateral switch. Otherwise ON rearms lateral in standby,
    // since a main that stayed on through boot can expire before selfdrived is ready.
    const bool tja_button = GET_BIT(msg, MAZDA_TJA_BUTTON_BIT);
    const bool mode_y_button = safety.acc_main_on && GET_BIT(msg, MAZDA_MODE_Y_BIT);
    bool lateral_button = safety_setup.mazda_tja_button ? tja_button : mode_y_button;
    safety.mads_button_press = lateral_button ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
  }

  // the radar teardown reads the pedal its own way (mazda_teardown_rx)
  if (!safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    const uint32_t gas = GET_BYTES_BE(msg, 4, 2) >> 4;
    safety.gas_pressed = safety.gas_pressed ? (gas >= MAZDA_GAS_PRESSED_HOLD) : (gas > MAZDA_GAS_PRESSED_ON);
  }

  if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
    safety.brake_pressed = GET_BIT(msg, 4U);
    // The live MRCC arm from the body's own PEDALS bits, the sample mrcc_armed_raw reads, so the
    // MRCC-off exception opens on the frame the controller first sends (CRZ_CTRL lags it).
    safety.mazda_acc_armed = GET_BIT(msg, 2U) || GET_BIT(msg, 3U);
  }

  // The longitudinal arbitration (cruise state from PEDALS, the MADS main edge, the
  // engage qualifier) now lives in mazda_teardown_rx, which mazda_teardown.h owns.
  // Keeping the old inline copy here would run it twice: two exit_controls() calls,
  // two engage-button decrements and two main-off debounce counters per frame.
  if (safety_setup.mazda_angle) {
    mazda_angle_rx(msg);
  }
  if (safety_setup.mazda_longitudinal) {
    mazda_teardown_rx(msg);
  }
}

static bool mazda_is_lka_addr(int addr) {
  return (((unsigned int)addr == MAZDA_LKAS) || ((unsigned int)addr == MAZDA_LKAS_HUD));
}

// The EPS maps the request to torque through a table with two bends: past 660 counts a request
// count moves the delivered torque a fifth to a quarter as far, up to 1320. How many of the counts
// between two requests lie in that zone, on either side of zero.
#define MAZDA_EPS_KNEE 660
#define MAZDA_EPS_PLATEAU 1320
static int mazda_flat_span(int a, int b) {
  int lo = safety_min_int(a, b);
  int hi = safety_max_int(a, b);
  int pos = safety_min_int(hi, MAZDA_EPS_PLATEAU) - safety_max_int(lo, MAZDA_EPS_KNEE);
  int neg = safety_min_int(hi, -MAZDA_EPS_KNEE) - safety_max_int(lo, -MAZDA_EPS_PLATEAU);
  return safety_max_int(pos, 0) + safety_max_int(neg, 0);
}

// openpilot's 0x243 on the torque EPS
static bool mazda_torque_lkas_tx(const CANPacket_t *msg) {
  const TorqueSteeringLimits MAZDA_STEERING_LIMITS = {
    .max_torque = 800,
    .max_rate_up = 10,
    .max_rate_down = 25,
    .max_rt_delta = 300,
    .driver_torque_multiplier = 1,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  // The 2022 EPS's envelope, which MAZDA_PARAM_EPS_HW selects over the one above. max_torque is
  // where the EPS's own map stops giving more torque (its plateau below 40 km/h; it limits itself
  // to 622 counts from 50 km/h). The rate is about the EPS's 933 counts/s slew at 100 Hz, with
  // max_rate_down equal to the controller retreat rate so driver-limit winddown frames remain
  // valid. A count inside the map's flat zone weighs 2/7 of one outside it, in both rates and in
  // the real-time delta: 35 a frame there delivers what 10 a frame does below the knee.
  // CarControllerParams.request_delta is the controller's copy.
  int desired_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0xFFFU, 2048);
  const int eps_hw_rate = (70 + (5 * mazda_flat_span(safety.desired_torque_last, desired_torque))) / 7;
  const TorqueSteeringLimits MAZDA_EPS_HW_STEERING_LIMITS = {
    .max_torque = MAZDA_EPS_PLATEAU,
    .max_rate_up = eps_hw_rate,
    .max_rate_down = eps_hw_rate,
    .max_rt_delta = (2240 + (5 * mazda_flat_span(safety.rt_torque_last, desired_torque))) / 7,
    .driver_torque_multiplier = 15,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  bool tx = true;
  const TorqueSteeringLimits *limits = &MAZDA_STEERING_LIMITS;
  if (safety_setup.mazda_eps_hw) {
    limits = &MAZDA_EPS_HW_STEERING_LIMITS;
  }
  if (steer_torque_cmd_checks(desired_torque, true, *limits)) {
    tx = false;
  }
  // never an angle frame: P+8 below the camera's BIT_1 is zero in every torque frame
  const uint32_t p8 = (((uint32_t)msg->data[3] & 0x3FU) << 6) | ((uint32_t)msg->data[4] >> 2);
  if ((p8 & 0x7FFU) != 0U) {
    tx = false;
  }

  // Run after steering checks, which reset rate-limit state while disengaged.
  if (!mazda_openpilot_controlling()) {
    tx = false;
  }
  return tx;
}

static bool mazda_tx_hook(const CANPacket_t *msg) {
  bool tx = true;

  // steer cmd checks
  if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
    tx = safety_setup.mazda_angle ? mazda_angle_lkas_tx(msg) : mazda_torque_lkas_tx(msg);
  }
  if (msg_matches(msg, MAZDA_LKAS_HUD, MAZDA_MAIN) && !mazda_openpilot_controlling()) {
    tx = false;
  }

  // longitudinal: openpilot's radar frames, by mode
  if (safety_setup.mazda_longitudinal && mazda_teardown_tx_blocked(msg)) {
    tx = false;
  }
  // Radar race: openpilot's CRZ_INFO and CRZ_CTRL never go out as sent. The race and shadow slots keep them, and
  // mazda_race_build / mazda_shadow_build take only the accel, the standstill bits and the lead from them, the accel
  // only while controls are allowed (mazda_race_allowed) or, of a request gone stale, to keep a stopped car stopped.
  if (safety_setup.mazda_radar_race && msg_matches(msg, MAZDA_CRZ_INFO, MAZDA_MAIN)) {
    const int accel = mazda_crz_info_accel(msg);
    // parked calibration: any request in range, since only frames the radar marks inactive race
    // (mazda_race_build), and the PCM executes none of those
    const bool probe = safety_setup.mazda_race_probe && !safety.vehicle_moving;
    // a calibration request (its own ACC_ACTIVE clear) while stopped: mazda_race_build uses it only on the radar's
    // ACC-off frames, and never as a command
    const bool calibrate = !GET_BIT(msg, MAZDA_CRZ_INFO_ACC_ACTIVE_BIT) && !safety.vehicle_moving && (accel < 0);
    const bool allowed = (mazda_race_allowed() || probe || calibrate) &&
                         !safety_max_limit_check(accel, MAZDA_LONG_LIMITS.max_accel, MAZDA_LONG_LIMITS.min_accel);
    if (!allowed && (accel != MAZDA_LONG_LIMITS.inactive_accel)) {
      tx = false;
    }
  }
  if (safety_setup.mazda_radar_race && msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN) &&
      (mazda_crz_ctrl_lead_distance(msg) > MAZDA_CRZ_CTRL_LEAD_DIST_MAX)) {
    tx = false;
  }

  // the vehicle page's tire reads (sunnypilot/car/mazda/tpms.py), and nothing else to that address
  if (msg_matches(msg, MAZDA_TPMS_UDS, MAZDA_MAIN) && !mazda_tpms_read_ok(msg)) {
    tx = false;
  }

  // cruise buttons check
  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // allow resume spamming while controls allowed, but
    // only allow cancel while controls not allowed
    bool cancel_cmd = (msg->data[0] == 0x1U);
    const bool mrcc_off_candidate = !GET_BIT(msg, 16U) && GET_BIT(msg, 15U);
    const bool mrcc_off_cmd = safety_setup.mazda_tja_button && safety.mazda_acc_armed && mazda_mrcc_off_msg_valid(msg);
    if (!safety.controls_allowed && !cancel_cmd && !mrcc_off_cmd) {
      tx = false;
    }
    // An MRCC-off-shaped frame is either the exact narrow exception or invalid; it cannot
    // borrow the normal cancel authorization as a composite command.
    if (mrcc_off_candidate && !mrcc_off_cmd) {
      tx = false;
    }
    // The TJA button is never pressed on the car's side: it would toggle MADS through the
    // rx hook and arm MRCC in the body.
    if (GET_BIT(msg, MAZDA_TJA_BUTTON_BIT)) {
      tx = false;
    }
  }

  return tx;
}

// The camera's LKAS frames reach the car whenever openpilot is not steering (static blocking is off for them).
static bool mazda_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == MAZDA_CAM) {
    if (mazda_is_lka_addr(addr)) {
      block_msg = mazda_openpilot_controlling();
    }
  }

  return block_msg;
}

// With the radar live (stock longitudinal, the race) the camera's copy of CRZ_BTNS loses the driver's TJA press, so
// the camera never arms its own TJA/CTS to co-steer with openpilot. The car side keeps the press. SAFETY.md has why.
static void mazda_fwd_clear(const CANPacket_t *msg, uint8_t *clear) {
  if (!safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    clear[MAZDA_TJA_BUTTON_BIT / 8U] = (uint8_t)(1U << (MAZDA_TJA_BUTTON_BIT % 8U));
  }
}

#define MAZDA_COMMON_RX_CHECKS \
  {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

// Radar teardown: everything but CRZ_CTRL, which intentionally disappears after the teardown.
#define MAZDA_LONG_RX_CHECKS \
  {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

#define MAZDA_RACE_RX_CHECKS \
  {.msg = {{MAZDA_CRZ_INFO,     0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},

#define MAZDA_ANGLE_RX_CHECKS \
  {.msg = {{MAZDA_STEER,        0, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_WHEEL_SPEEDS, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

#define MAZDA_COMMON_TX_MSGS \
  {MAZDA_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false}, \
  {MAZDA_LKAS_HUD, 0, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MAZDA_TPMS_UDS, 0, 8, .check_relay = false},

static safety_config mazda_init(uint16_t param) {
  static const CanMsg MAZDA_TX_MSGS[] = {
    MAZDA_COMMON_TX_MSGS
  };

  // The radar keeps sending its own CRZ_INFO and CRZ_CTRL, so no relay check.
  static const CanMsg MAZDA_RACE_TX_MSGS[] = {
    MAZDA_COMMON_TX_MSGS
    {MAZDA_CRZ_INFO, 0, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, 0, 8, .check_relay = false},
  };

  // Radar teardown: replaced-radar addresses omit relay checks because the radar remains live
  // during boot and hand-back. carstate enforces single ownership instead.
  static const CanMsg MAZDA_LONG_TX_MSGS[] = {
    MAZDA_COMMON_TX_MSGS
    {MAZDA_CRZ_INFO, 0, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, 0, 8, .check_relay = false},
    {MAZDA_RADAR_STATIC, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_1, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_2, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_3, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_4, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_5, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_6, 0, 8, .check_relay = false},
    {MAZDA_RADAR_UDS, 0, 8, .check_relay = false},
    {MAZDA_CRZ_INFO, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_STATIC, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_1, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_2, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_3, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_4, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_5, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_6, MAZDA_CAM, 8, .check_relay = false},
  };

  static const RxCheck mazda_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
  };

  static const RxCheck mazda_long_rx_checks[] = {
    MAZDA_LONG_RX_CHECKS
  };

  static const RxCheck mazda_long_angle_rx_checks[] = {
    MAZDA_LONG_RX_CHECKS
    MAZDA_ANGLE_RX_CHECKS
  };

  // The radar's own CRZ_INFO must stay alive and intact: it is the frame the race copies.
  static const RxCheck mazda_race_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
    MAZDA_RACE_RX_CHECKS
  };

  // The angle EPS adds the steering angle, which its checks measure against, and the wheel speeds (a second speed).
  static const RxCheck mazda_angle_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
    MAZDA_ANGLE_RX_CHECKS
  };

  static const RxCheck mazda_race_angle_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
    MAZDA_RACE_RX_CHECKS
    MAZDA_ANGLE_RX_CHECKS
  };

  // the two longitudinal modes exclude each other: with both bits set neither runs
  const bool radar_race = GET_FLAG(param, MAZDA_PARAM_RADAR_RACE);
  const bool longitudinal = GET_FLAG(param, MAZDA_PARAM_LONG);
  safety_setup.mazda_radar_race = radar_race && !longitudinal;
  safety_setup.mazda_longitudinal = longitudinal && !radar_race;
  safety_setup.mazda_race_probe = safety_setup.mazda_radar_race && GET_FLAG(param, MAZDA_PARAM_RACE_PROBE);
  safety_setup.mazda_race_few_holds = safety_setup.mazda_radar_race && GET_FLAG(param, MAZDA_PARAM_RACE_FEW_HOLDS);
  safety_setup.mazda_eps_hw = GET_FLAG(param, MAZDA_PARAM_EPS_HW);
  safety_setup.mazda_tja_button = GET_FLAG(safety_setup.current_safety_param_sp, MAZDA_PARAM_SP_TJA_BUTTON);
  safety_setup.mazda_angle = GET_FLAG(param, MAZDA_PARAM_ANGLE);
  safety_setup.mazda_tpms = GET_FLAG(param, MAZDA_PARAM_TPMS);

  safety_config ret = BUILD_SAFETY_CFG(mazda_rx_checks, MAZDA_TX_MSGS);
  if (safety_setup.mazda_longitudinal && safety_setup.mazda_angle) {
    ret = BUILD_SAFETY_CFG(mazda_long_angle_rx_checks, MAZDA_LONG_TX_MSGS);
  } else if (safety_setup.mazda_longitudinal) {
    ret = BUILD_SAFETY_CFG(mazda_long_rx_checks, MAZDA_LONG_TX_MSGS);
  } else if (safety_setup.mazda_radar_race && safety_setup.mazda_angle) {
    ret = BUILD_SAFETY_CFG(mazda_race_angle_rx_checks, MAZDA_RACE_TX_MSGS);
  } else if (safety_setup.mazda_radar_race) {
    ret = BUILD_SAFETY_CFG(mazda_race_rx_checks, MAZDA_RACE_TX_MSGS);
  } else if (safety_setup.mazda_angle) {
    ret = BUILD_SAFETY_CFG(mazda_angle_rx_checks, MAZDA_TX_MSGS);
  } else {
  }
  return ret;
}

static const safety_hooks mazda_hooks = {
  .init = mazda_init,
  .rx = mazda_rx_hook,
  .tx = mazda_tx_hook,
  .fwd = mazda_fwd_hook,
  .rx_unchecked = mazda_angle_rx_unchecked,
  .get_checksum = mazda_get_checksum,
  .compute_checksum = mazda_compute_checksum,
  .get_counter = mazda_get_counter,
  .race_slot = mazda_race_slot,
  .race_build = mazda_race_build,
  .race_echo = mazda_race_echo,
  .race_idle = mazda_race_idle,
  .shadow_slot = mazda_shadow_slot,
  .shadow_build = mazda_shadow_build,
  .fwd_clear = mazda_fwd_clear,
};

#endif  // SAFETY_MODES_MAZDA_H
