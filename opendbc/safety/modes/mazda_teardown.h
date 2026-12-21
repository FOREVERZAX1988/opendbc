#ifndef SAFETY_MODES_MAZDA_TEARDOWN_H
#define SAFETY_MODES_MAZDA_TEARDOWN_H

#include "opendbc/safety/modes/mazda_common.h"

// Mazda radar-teardown longitudinal (MAZDA_PARAM_LONG): openpilot puts the radar in its programming
// session over UDS, which silences it, and sends the radar's frames itself on both sides of the harness.
// Cruise state then comes from PEDALS, since the radar's CRZ_CTRL is gone. The radar's own emergency
// braking is off for as long as it is silenced. Nothing here runs without the flag.

// The radar's static and track frames openpilot stands in for, and its UDS address
#define MAZDA_RADAR_STATIC  0x499U
#define MAZDA_RADAR_TRACK_1 0x361U
#define MAZDA_RADAR_TRACK_2 0x362U
#define MAZDA_RADAR_TRACK_3 0x363U
#define MAZDA_RADAR_TRACK_4 0x364U
#define MAZDA_RADAR_TRACK_5 0x365U
#define MAZDA_RADAR_TRACK_6 0x366U
#define MAZDA_RADAR_UDS     0x764U

// Keep SET/RES intent fresh until PEDALS reports engagement.
#define MAZDA_ENGAGE_BTN_WINDOW 10U
// Both PEDALS cruise bits low for this many samples is a main-off: values'
// MAIN_OFF_DEBOUNCE_SAMPLES, which carstate counts the same way.
#define MAZDA_MAIN_OFF_DEBOUNCE 10U

// Replaced-radar frames must be one of the stock captures (mazdacan.py): every byte
// pinned, and on the tracks only the counter nibble in byte 7 free. The 0x499 static frame has one
// capture per radar generation; the controller picks the dialect.
typedef struct {
  unsigned int addr;
  uint8_t data[8];
  uint8_t last_byte_mask;
} MazdaRadarCapture;

static bool mazda_radar_capture_msg_valid(const CANPacket_t *msg) {
  static const MazdaRadarCapture MAZDA_RADAR_CAPTURES[] = {
    {MAZDA_RADAR_STATIC,  {0x00U, 0x08U, 0xc0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U}, 0xffU},  // 2022 family
    {MAZDA_RADAR_STATIC,  {0x00U, 0x98U, 0x40U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U}, 0xffU},  // G46L
    {MAZDA_RADAR_TRACK_1, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x80U}, 0xf0U},
    {MAZDA_RADAR_TRACK_2, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc7U, 0x8cU, 0x80U}, 0xf0U},
    {MAZDA_RADAR_TRACK_3, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x00U}, 0xf0U},
    {MAZDA_RADAR_TRACK_4, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x00U}, 0xf0U},
    {MAZDA_RADAR_TRACK_5, {0xffU, 0xf7U, 0xfeU, 0x7fU, 0xfbU, 0xffU, 0x3fU, 0xc0U}, 0xf0U},
    {MAZDA_RADAR_TRACK_6, {0xffU, 0xf7U, 0xfeU, 0x7fU, 0xfbU, 0xffU, 0x3fU, 0xc0U}, 0xf0U},
  };

  bool valid = false;

  for (unsigned int i = 0U; i < (sizeof(MAZDA_RADAR_CAPTURES) / sizeof(MazdaRadarCapture)); i++) {
    const MazdaRadarCapture *capture = &MAZDA_RADAR_CAPTURES[i];
    if (capture->addr == msg->addr) {
      bool match = (msg->data[7] & capture->last_byte_mask) == capture->data[7];
      for (int j = 0; j < 7; j++) {
        match = match && (msg->data[j] == capture->data[j]);
      }
      valid = valid || match;
    }
  }

  return valid;
}

// Runs after mazda_rx_hook's own handling of the same message.
static void mazda_teardown_rx(const CANPacket_t *msg) {
  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // A physical cancel press always exits controls.
    if (GET_BIT(msg, 0U)) {
      exit_controls();
    }
    // Record SET/RES intent for the engagement qualifier below.
    if (GET_BIT(msg, 2U) || GET_BIT(msg, 4U) || GET_BIT(msg, 5U)) {
      safety.mazda_engage_btn_frames = MAZDA_ENGAGE_BTN_WINDOW;
    } else if (safety.mazda_engage_btn_frames > 0U) {
      safety.mazda_engage_btn_frames -= 1U;
    } else {
    }
  }

  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    // the radar teardown keeps develop's reading: any pedal is a press
    safety.gas_pressed = (msg->data[4] | (msg->data[5] & 0xF0U)) != 0U;
  }

  if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
    // Derive cruise state from PEDALS after radar teardown.
    bool cruise_engaged = GET_BIT(msg, 3U);
    bool brake_free = !safety.brake_pressed && !safety.brake_pressed_prev;

    // Main mirrors carstate's cruise_available sample for sample: a main that falls on one side
    // only steers MADS into rejected frames.
    if (safety_setup.mazda_tja_button) {
      // the button is the lateral switch; MRCC is cruise only
    } else if (safety.mazda_acc_armed) {
      // The radar takeover gates cruise (controls_allowed below), never main.
      safety.acc_main_on = true;
      safety.mazda_main_off_samples = 0U;
    } else {
      if (safety.mazda_main_off_samples < MAZDA_MAIN_OFF_DEBOUNCE) {
        safety.mazda_main_off_samples += 1U;
      }
      if (safety.mazda_main_off_samples >= MAZDA_MAIN_OFF_DEBOUNCE) {
        safety.acc_main_on = false;
      }
    }

    if (safety.mazda_acc_armed || safety.cruise_engaged_prev || brake_free) {
      // Require recent SET/RES intent on the engaged edge; ACC_ACTIVE alone may acknowledge
      // synthetic traffic rather than a driver request.
      if (cruise_engaged && !safety.cruise_engaged_prev && (safety.mazda_engage_btn_frames > 0U)) {
        enter_controls();
      }
      if (!cruise_engaged) {
        exit_controls();
      }
      safety.cruise_engaged_prev = cruise_engaged;
    }
  }
}

// openpilot's stand-in radar frames, on the main and the camera bus alike (the teardown TX list admits both):
// true for one this mode refuses.
static bool mazda_teardown_tx_blocked(const CANPacket_t *msg) {
  bool blocked = false;

  if (msg->addr == MAZDA_CRZ_INFO) {
    // Allow byte-exact stock standby patterns with the raw 8190 command sentinel.
    bool stock_standby = (msg->data[0] == 0x01U) && (msg->data[1] == 0xffU) &&
                         (msg->data[2] == 0xe3U) && (msg->data[3] == 0xffU) &&
                         ((msg->data[4] & 0xfbU) == 0xc0U) &&
                         ((msg->data[5] & 0x7fU) == 0x00U) &&
                         ((msg->data[6] & 0xf0U) == 0x00U) &&
                         (msg->data[7] == ((0xffU - ((msg->data[0] + msg->data[1] + msg->data[2] + msg->data[3] +
                                                     msg->data[4] + msg->data[5] + msg->data[6]) & 0xffU)) & 0xffU));
    if (!stock_standby && longitudinal_accel_checks(mazda_crz_info_accel(msg), MAZDA_LONG_LIMITS)) {
      blocked = true;
    }

    // ACC_ACTIVE requires prior controls permission established from the physical SET edge.
    bool acc_active = GET_BIT(msg, MAZDA_CRZ_INFO_ACC_ACTIVE_BIT);
    if (!safety.controls_allowed && acc_active) {
      blocked = true;
    }
  }

  if (msg->addr == MAZDA_CRZ_CTRL) {
    bool cruise_active = GET_BIT(msg, MAZDA_CRZ_CTRL_ACTIVE_BIT);
    if (!safety.controls_allowed && cruise_active) {
      blocked = true;
    }
  }

  bool radar_frame = (msg->addr == MAZDA_RADAR_STATIC) || ((msg->addr >= MAZDA_RADAR_TRACK_1) && (msg->addr <= MAZDA_RADAR_TRACK_6));
  if (radar_frame && !mazda_radar_capture_msg_valid(msg)) {
    blocked = true;
  }

  if (msg_matches(msg, MAZDA_RADAR_UDS, MAZDA_MAIN)) {
    // Allow tester-present and session control only. The programming session silences the radar, and its AEB with
    // it, so it is taken only at a standstill (radar_session.py asks only then); the default session, which wakes
    // the radar, any time.
    bool tester_present = (msg->data[0] == 0x02U) && (msg->data[1] == 0x3eU) && (msg->data[2] == 0x80U);
    bool session_control = (msg->data[0] == 0x02U) && (msg->data[1] == 0x10U) &&
                           ((msg->data[2] == 0x01U) || ((msg->data[2] == 0x02U) && !safety.vehicle_moving));
    if (!tester_present && !session_control) {
      blocked = true;
    }
  }

  return blocked;
}

#endif  // SAFETY_MODES_MAZDA_TEARDOWN_H
