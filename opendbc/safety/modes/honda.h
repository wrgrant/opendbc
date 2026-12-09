#pragma once

#include "opendbc/safety/declarations.h"

// All common address checks except SCM_BUTTONS which isn't on one Nidec safety configuration
#define HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(pt_bus)                                                                                      \
  {.msg = {{0x1A6, (pt_bus), 8, 25U, .max_counter = 3U, .ignore_quality_flag = true},                  /* SCM_BUTTONS */       \
           {0x296, (pt_bus), 4, 25U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }}},                                 \
  {.msg = {{0x158, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* ENGINE_DATA */      \
  {.msg = {{0x17C, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* POWERTRAIN_DATA */  \

#define HONDA_COMMON_RX_CHECKS(pt_bus)                                                                                                  \
  HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(pt_bus)                                                                                        \
  {.msg = {{0x326, (pt_bus), 8, 10U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* SCM_FEEDBACK */  \

// Alternate brake message is used on some Honda Bosch, and Honda Bosch radarless (where PT bus is 0)
#define HONDA_ALT_BRAKE_ADDR_CHECK(pt_bus)                                                                                              \
  {.msg = {{0x1BE, (pt_bus), 3, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* BRAKE_MODULE */  \

#define HONDA_GAS_INTERCEPTOR_ADDR_CHECK \
  {.msg = {{0x201, 0, 6, 50U, .max_counter = 15U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define HONDA_N_LATERAL_TX_MSGS \
  {0xE4,  0, 5, .check_relay = true},   \
  {0x194, 0, 4, .check_relay = true},   \
  {0x33D, 0, 5, .check_relay = true},   \

#define HONDA_N_COMMON_TX_MSGS \
  HONDA_N_LATERAL_TX_MSGS               \
  {0x1FA, 0, 8, .check_relay = false},  \
  {0x30C, 0, 8, .check_relay = true},   \

enum {
  HONDA_BTN_NONE = 0,
  HONDA_BTN_MAIN = 1,
  HONDA_BTN_CANCEL = 2,
  HONDA_BTN_SET = 3,
  HONDA_BTN_RESUME = 4,
};

static int honda_brake = 0;
static bool honda_brake_switch_prev = false;
static bool honda_alt_brake_msg = false;
static bool honda_fwd_brake = false;
static bool honda_bosch_long = false;
static bool honda_bosch_radarless = false;
static bool honda_bosch_canfd = false;
static bool honda_nidec_hybrid = false;
static bool honda_nidec_stock_long = false;  // sunnypilot: Nidec with the stock ACC doing gas and brake
static bool honda_eps_angle = false;         // v9: dedicated 0xE6 EPS-side angle control mode
static bool honda_e6_seen = false;
static uint8_t honda_e6_last_cnt = 0U;
static bool honda_angle_req_prev = false;
typedef enum {HONDA_NIDEC, HONDA_BOSCH} HondaHw;
static HondaHw honda_hw = HONDA_NIDEC;

static unsigned int honda_get_pt_bus(void) {
  return ((honda_hw == HONDA_BOSCH) && !honda_bosch_radarless && !honda_bosch_canfd) ? 1U : 0U;
}

static uint32_t honda_get_checksum(const CANPacket_t *msg) {
  int checksum_byte = GET_LEN(msg) - 1U;
  return (uint8_t)(msg->data[checksum_byte]) & 0xFU;
}

static uint32_t honda_compute_checksum(const CANPacket_t *msg) {
  int len = GET_LEN(msg);
  uint8_t checksum = 0U;
  unsigned int addr = msg->addr;
  while (addr > 0U) {
    checksum += (uint8_t)(addr & 0xFU); addr >>= 4;
  }
  for (int j = 0; j < len; j++) {
    uint8_t byte = msg->data[j];
    checksum += (uint8_t)(byte & 0xFU) + (byte >> 4U);
    if (j == (len - 1)) {
      checksum -= (byte & 0xFU);  // remove checksum in message
    }
  }
  return (uint8_t)((8U - checksum) & 0xFU);
}

static uint8_t honda_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0U;
  if (msg->addr == 0x201U) {
    // Signal: PEDAL_COUNTER
    cnt = msg->data[4] & 0x0FU;
  } else {
    int counter_byte = GET_LEN(msg) - 1U;
    cnt = (msg->data[counter_byte] >> 4U) & 0x3U;
  }
  return cnt;
}

static int HONDA_GET_INTERCEPTOR(const CANPacket_t *msg) {
  uint16_t val1 = (uint16_t)((uint16_t)msg->data[0] << 8U) | (uint16_t)msg->data[1];
  uint16_t val2 = (uint16_t)((uint16_t)msg->data[2] << 8U) | (uint16_t)msg->data[3];
  uint16_t avg  = (uint16_t)((val1 + val2) / 2U);

  return (int)avg;
}

static void honda_rx_hook(const CANPacket_t *msg) {
  const bool pcm_cruise = ((honda_hw == HONDA_BOSCH) && !honda_bosch_long) || ((honda_hw == HONDA_NIDEC) && !enable_gas_interceptor);
  unsigned int pt_bus = honda_get_pt_bus();

  // sample speed
  if (msg->addr == 0x158U) {
    uint16_t raw_speed = (uint16_t)(((uint16_t)msg->data[0] << 8U) | msg->data[1]);
    vehicle_moving = raw_speed != 0U;
    if (honda_eps_angle) {
      UPDATE_VEHICLE_SPEED((float)raw_speed * 0.01f / 3.6f);
    }
  }

  // sample measured steering angle (0x156: 0.1 deg/LSB RIGHT+ -> 0.125 deg/LSB = *4/5)
  if (honda_eps_angle && msg_matches(msg, 0x156U, 0U)) {
    int angle_meas_new = to_signed(((int)msg->data[0] << 8) | (int)msg->data[1], 16);
    update_sample(&angle_meas, (angle_meas_new * 4) / 5);
  }

  // check ACC main state
  // 0x326 for all Bosch and some Nidec, 0x1A6 for some Nidec
  if ((msg->addr == 0x326U) || (msg->addr == 0x1A6U)) {
    acc_main_on = GET_BIT(msg, ((msg->addr == 0x326U) ? 28U : 47U));
    if (!acc_main_on) {
      controls_allowed = false;
    }
  }

  // enter controls when PCM enters cruise state
  if (pcm_cruise && (msg->addr == 0x17CU)) {
    const bool cruise_engaged = GET_BIT(msg, 38U);
    // engage on rising edge
    if (cruise_engaged && !cruise_engaged_prev) {
      controls_allowed = true;
    }

    // Since some Nidec cars can brake down to 0 after the PCM disengages,
    // we don't disengage when the PCM does.
    if (!cruise_engaged && (honda_hw != HONDA_NIDEC)) {
      controls_allowed = false;
    }
    cruise_engaged_prev = cruise_engaged;
  }

  // state machine to enter and exit controls for button enabling
  // 0x1A6 for the ILX, 0x296 for the Civic Touring
  if (msg_matches(msg, 0x1A6U, pt_bus) || msg_matches(msg, 0x296U, pt_bus)) {
    int button = (msg->data[0] & 0xE0U) >> 5;

    int cruise_setting = (msg->data[(msg->addr == 0x296U) ? 0U : 5U] & 0x0CU) >> 2U;
    if (cruise_setting == 1) {
      mads_button_press = MADS_BUTTON_PRESSED;
    } else if (cruise_setting == 0) {
      mads_button_press = MADS_BUTTON_NOT_PRESSED;
    } else {
    }

    // enter controls on the falling edge of set or resume
    bool set = (button != HONDA_BTN_SET) && (cruise_button_prev == HONDA_BTN_SET);
    bool res = (button != HONDA_BTN_RESUME) && (cruise_button_prev == HONDA_BTN_RESUME);
    if (acc_main_on && !pcm_cruise && (set || res)) {
      controls_allowed = true;
    }

    // exit controls once main or cancel are pressed
    if ((button == HONDA_BTN_MAIN) || (button == HONDA_BTN_CANCEL)) {
      controls_allowed = false;
    }
    cruise_button_prev = button;
  }

  // user brake signal on 0x17C reports applied brake from computer brake on accord
  // and crv, which prevents the usual brake safety from working correctly. these
  // cars have a signal on 0x1BE which only detects user's brake being applied so
  // in these cases, this is used instead.
  // most hondas: 0x17C
  // accord, crv: 0x1BE
  if (honda_alt_brake_msg) {
    if (msg->addr == 0x1BEU) {
      brake_pressed = GET_BIT(msg, 4U);
    }
  } else {
    if (msg->addr == 0x17CU) {
      // also if brake switch is 1 for two CAN frames, as brake pressed is delayed
      const bool brake_switch = GET_BIT(msg, 32U);
      brake_pressed = (GET_BIT(msg, 53U)) || (brake_switch && honda_brake_switch_prev);
      honda_brake_switch_prev = brake_switch;
    }
  }

  // length check because bosch hardware also uses this id (0x201 w/ len = 8)
  if (msg->addr == 0x201U) {
    // panda interceptor threshold needs to be equivalent to openpilot threshold to avoid controls mismatches
    // If thresholds are mismatched then it is possible for panda to see the gas fall and rise while openpilot is in the pre-enabled state
    // Threshold calculated from DBC gains: round(((83.3 / 0.253984064) + (83.3 / 0.126992032)) / 2) = 492
    const int honda_gas_interceptor_thrsld = 492;

    int gas_interceptor = HONDA_GET_INTERCEPTOR(msg);
    gas_pressed = gas_interceptor > honda_gas_interceptor_thrsld;

    gas_interceptor_prev = gas_interceptor;
  }

  if (!enable_gas_interceptor) {
    if (msg->addr == 0x17CU) {
      gas_pressed = msg->data[0] != 0U;
    }
  }

  // disable stock Honda AEB in alternative experience
  if (!(alternative_experience & ALT_EXP_DISABLE_STOCK_AEB)) {
    if (msg_matches(msg, 0x1FAU, 2U)) {
      bool honda_stock_aeb = GET_BIT(msg, 29U);
      int honda_stock_brake = (msg->data[0] << 2) | (msg->data[1] >> 6);

      if (honda_nidec_hybrid) {
        honda_stock_brake = (msg->data[6] << 2) | (msg->data[7] >> 6);
      }

      // Forward AEB when stock braking is higher than openpilot braking
      // only stop forwarding when AEB event is over
      if (!honda_stock_aeb) {
        honda_fwd_brake = false;
      } else if (honda_stock_brake >= honda_brake) {
        honda_fwd_brake = true;
      } else {
        // Leave Honda forward brake as is
      }
    }
  }
}

static bool honda_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits HONDA_BOSCH_LONG_LIMITS = {
    .max_accel = 200,   // accel is used for brakes
    .min_accel = -350,

    .max_gas = 2000,
    .inactive_gas = -30000,
  };

  const LongitudinalLimits HONDA_NIDEC_LONG_LIMITS = {
    .max_gas = 198,  // 0xc6
    .max_brake = 255,

    .inactive_speed = 0,
  };

  bool tx = true;

  unsigned int bus_pt = honda_get_pt_bus();
  unsigned int bus_buttons = (honda_bosch_radarless) ? 2U : bus_pt;  // the camera controls ACC on radarless Bosch cars

  // ACC_HUD: safety check (nidec w/o pedal)
  if (msg_matches(msg, 0x30CU, bus_pt)) {
    int pcm_speed = (msg->data[0] << 8) | msg->data[1];
    int pcm_gas = msg->data[2];

    bool violation = false;
    violation |= longitudinal_speed_checks(pcm_speed, HONDA_NIDEC_LONG_LIMITS);
    violation |= longitudinal_gas_checks(pcm_gas, HONDA_NIDEC_LONG_LIMITS);
    if (violation) {
      tx = false;
    }
  }

  // BRAKE: safety check (nidec)
  if (msg_matches(msg, 0x1FAU, bus_pt)) {
    honda_brake = (msg->data[0] << 2) + ((msg->data[1] >> 6) & 0x3U);

    if (honda_nidec_hybrid) {
      honda_brake = (msg->data[6] << 2) + ((msg->data[7] >> 6) & 0x3U);
    }

    if (longitudinal_brake_checks(honda_brake, HONDA_NIDEC_LONG_LIMITS)) {
      tx = false;
    }
    if (honda_fwd_brake) {
      tx = false;
    }

    // AEB: block all actuation. stock AEB messages are forwarded from the camera instead
    bool aeb_req = GET_BIT(msg, 29U);  // AEB_REQ_1
    int aeb_req_2 = msg->data[3] & 0x7U;  // AEB_REQ_2
    int aeb_status = msg->data[5] & 0x3U;  // AEB_STATUS
    if (aeb_req || (aeb_req_2 != 0) || (aeb_status != 0)) {
      tx = false;
    }
  }

  // BRAKE/GAS: safety check (bosch)
  if (msg_matches(msg, 0x1DFU, bus_pt)) {
    int accel = (msg->data[3] << 3) | ((msg->data[4] >> 5) & 0x7U);
    accel = to_signed(accel, 11);

    int gas = (msg->data[0] << 8) | msg->data[1];
    gas = to_signed(gas, 16);

    bool violation = false;
    violation |= longitudinal_accel_checks(accel, HONDA_BOSCH_LONG_LIMITS);
    violation |= longitudinal_gas_checks(gas, HONDA_BOSCH_LONG_LIMITS);

    // AEB: block all actuation
    violation |= GET_BIT(msg, 33U);  // AEB_STATUS
    violation |= GET_BIT(msg, 43U);  // AEB_PREPARE
    violation |= GET_BIT(msg, 47U);  // AEB_BRAKING
    if (violation) {
      tx = false;
    }
  }

  // ACCEL: safety check (radarless)
  if (msg_matches(msg, 0x1C8U, bus_pt)) {
    int accel = (msg->data[0] << 4) | (msg->data[1] >> 4);
    accel = to_signed(accel, 12);

    bool violation = false;
    violation |= longitudinal_accel_checks(accel, HONDA_BOSCH_LONG_LIMITS);

    // AEB: block all actuation
    violation |= GET_BIT(msg, 33U);  // AEB_STATUS
    violation |= GET_BIT(msg, 43U);  // AEB_PREPARE
    violation |= GET_BIT(msg, 47U);  // AEB_BRAKING
    if (violation) {
      tx = false;
    }
  }

  // STEER: safety check
  if ((msg->addr == 0xE4U) || (msg->addr == 0x194U)) {
    bool steer_applied = (msg->data[0] | msg->data[1]) != 0U;
    if (!(controls_allowed || controls_allowed_lateral)) {
      if (steer_applied) {
        tx = false;
      }
    }
    // v9 mutual exclusion: never allow nonzero 0xE4 torque while Feature Bit 2 (Angle Mode) is set in b3!
    if (honda_eps_angle && (msg->addr == 0xE4U) && ((msg->data[3] & 0x04U) != 0U) && steer_applied) {
      tx = false;
    }
  }

  // v9 EPS ANGLE: dedicated 0xE6 angle command safety check (0.125 deg/LSB, b2[7]=ANGLE_REQ)
  if (msg_matches(msg, 0xE6U, 0U)) {
    if (!honda_eps_angle) {
      tx = false;
    } else {
      static const AngleSteeringLimits HONDA_EPS_ANGLE_LIMITS = {
        .max_angle = 4096,  // ±512.0 deg at 8 cts/deg
        .angle_deg_to_can = 8.0f,
        .angle_rate_up_lookup = {
          {5.0f, 15.0f, 35.0f},
          {3.0f, 1.2f, 0.4f}
        },
        .angle_rate_down_lookup = {
          {5.0f, 15.0f, 35.0f},
          {3.0f, 1.5f, 0.6f}
        },
        .frequency = 100U,
      };
      static const struct lookup_t HONDA_EPS_MAX_ANGLE_DEG = {
        {5.0f, 15.0f, 35.0f},
        {512.0f, 180.0f, 45.0f}
      };
      static const struct lookup_t HONDA_EPS_MAX_ERR_DEG = {
        {5.0f, 15.0f, 35.0f},
        {45.0f, 25.0f, 12.0f}
      };

      bool violation = false;
      // 1. Validate Honda 4-bit checksum and non-repeated 2-bit counter BEFORE mutating any state!
      if (honda_get_checksum(msg) != honda_compute_checksum(msg)) {
        violation = true;
      }
      uint8_t cnt = honda_get_counter(msg);
      if (honda_e6_seen && (cnt == honda_e6_last_cnt)) {
        violation = true;
      }

      int desired_angle = to_signed(((int)msg->data[0] << 8) | (int)msg->data[1], 16);
      bool steer_req = GET_BIT(msg, 23U);  // byte 2 bit 7 = ANGLE_REQ

      // 2. Run RT frequency check ONLY on active requests so valid ANGLE_REQ=0 disarms NEVER get blocked!
      if (steer_req && rt_angle_rate_limit_check(HONDA_EPS_ANGLE_LIMITS)) {
        violation = true;
      }

      // 3. No active request when controls are not allowed
      if (steer_req && !(controls_allowed || controls_allowed_lateral)) {
        violation = true;
      }

      if (!violation && steer_req) {
        const float meas_speed = SAFETY_MAX((vehicle_speed.min / VEHICLE_SPEED_FACTOR), 0.0f);
        const float fudged_speed = SAFETY_MAX(meas_speed - 1.0f, 0.0f);
        // Active absolute + exact measured-speed angle ceiling (45 deg takes effect right at 35.0 m/s!)
        int max_ang_can = (int)(safety_interpolate(HONDA_EPS_MAX_ANGLE_DEG, meas_speed) * 8.0f);
        max_ang_can = SAFETY_MIN(max_ang_can, HONDA_EPS_ANGLE_LIMITS.max_angle);
        violation |= safety_max_limit_check(desired_angle, max_ang_can, -max_ang_can);

        // Active measured-angle error bound around 0x156 SAS at exact measured speed
        int max_err_can = (int)(safety_interpolate(HONDA_EPS_MAX_ERR_DEG, meas_speed) * 8.0f) + 1;
        violation |= safety_max_limit_check(desired_angle, angle_meas.max + max_err_can, angle_meas.min - max_err_can);

        if (!honda_angle_req_prev) {
          // Clean bumpless re-entry within ±2.5 deg (±20 Q3) of Panda SAS (tolerates 1 deg phase lag!)
          violation |= safety_max_limit_check(desired_angle, angle_meas.max + 20, angle_meas.min - 20);
        } else {
          int delta_up = (int)(safety_interpolate(HONDA_EPS_ANGLE_LIMITS.angle_rate_up_lookup, fudged_speed) * 8.0f) + 1;
          int delta_dn = (int)(safety_interpolate(HONDA_EPS_ANGLE_LIMITS.angle_rate_down_lookup, fudged_speed) * 8.0f) + 1;
          int hi = desired_angle_last + ((desired_angle_last > 0) ? delta_up : delta_dn);
          int lo = desired_angle_last - ((desired_angle_last >= 0) ? delta_dn : delta_up);
          violation |= safety_max_limit_check(desired_angle, hi, lo);
        }
      }

      // 4. Commit command history ONLY when ALL checks pass!
      if (violation) {
        tx = false;
      } else {
        honda_e6_seen = true;
        honda_e6_last_cnt = cnt;
        if (steer_req) {
          desired_angle_last = desired_angle;
          honda_angle_req_prev = true;
        } else {
          // Unconditional disarm: ANGLE_REQ=0 is always safe even if SAS differs by 1 deg!
          desired_angle_last = SAFETY_CLAMP(angle_meas.values[0], -HONDA_EPS_ANGLE_LIMITS.max_angle, HONDA_EPS_ANGLE_LIMITS.max_angle);
          honda_angle_req_prev = false;
        }
      }
    }
  }

  // Bosch supplemental control check
  if (msg->addr == 0xE5U) {
    if ((GET_BYTES_64_LE(msg, 0, 8) & 0x00FFFFFFFFFFFFFFULL) != 0x0000000010800004ULL) {
      tx = false;
    }
  }

  // FORCE CANCEL: safety check only relevant when spamming the cancel button in Bosch HW
  // ensuring that only the cancel button press is sent (VAL 2) when controls are off.
  // This avoids unintended engagements while still allowing resume spam
  // Nidec stock longitudinal also sends SCM_BUTTONS (0x1A6 or 0x296, by SCM layout) to cancel the stock ACC
  const bool is_buttons_msg = msg_matches(msg, 0x296U, bus_buttons) || (honda_nidec_stock_long && msg_matches(msg, 0x1A6U, bus_buttons));
  if (is_buttons_msg && !controls_allowed) {
    if (((msg->data[0] >> 5) & 0x7U) != 2U) {
      tx = false;
    }
  }

  // Only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if (msg->addr == 0x18DAB0F1U) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // GAS: safety check (interceptor)
  if (msg->addr == 0x200U) {
    if (longitudinal_interceptor_checks(msg)) {
      tx = false;
    }
  }

  return tx;
}

static safety_config honda_nidec_init(uint16_t param) {
  // 0x1FA is dynamically forwarded based on stock AEB
  // 0xE4 is steering on all cars except CRV and RDX, 0x194 for CRV and RDX,
  // 0x1FA is brake control, 0x30C is acc hud, 0x33D is lkas hud
  static const CanMsg HONDA_N_TX_MSGS[] = {HONDA_N_COMMON_TX_MSGS};

  // Stock longitudinal: steering, LKAS HUD and cancel/resume buttons only. BRAKE_COMMAND (0x1FA) and
  // ACC_HUD (0x30C, which carries PCM gas and speed) are never sent; the stock ACC module's own are forwarded.
  static const CanMsg HONDA_N_STOCK_LONG_TX_MSGS[] = {
    HONDA_N_LATERAL_TX_MSGS
    {0x1A6, 0, 8, .check_relay = false},
    {0x296, 0, 4, .check_relay = false},
  };

  static const CanMsg HONDA_N_INTERCEPTOR_TX_MSGS[] = {
    HONDA_N_COMMON_TX_MSGS
    {0x200, 0, 6, .check_relay = false},
  };

  static const CanMsg HONDA_N_ANGLE_TX_MSGS[] = {
    HONDA_N_COMMON_TX_MSGS
    {0xE6, 0, 5, .check_relay = false},
  };

  static const CanMsg HONDA_N_ANGLE_STOCK_LONG_TX_MSGS[] = {
    HONDA_N_LATERAL_TX_MSGS
    {0xE6, 0, 5, .check_relay = false},
    {0x1A6, 0, 8, .check_relay = false},
    {0x296, 0, 4, .check_relay = false},
  };

  const uint16_t HONDA_PARAM_NIDEC_ALT = 4;

  const uint16_t HONDA_PARAM_SP_NIDEC_HYBRID = 1;
  const uint16_t HONDA_PARAM_GAS_INTERCEPTOR = 2;
  const uint16_t HONDA_PARAM_SP_STOCK_LONGITUDINAL = 4;
  const uint16_t HONDA_PARAM_SP_EPS_ANGLE = 8;

  honda_hw = HONDA_NIDEC;
  honda_brake = 0;
  honda_brake_switch_prev = false;
  honda_fwd_brake = false;
  honda_alt_brake_msg = false;
  honda_bosch_long = false;
  honda_bosch_radarless = false;
  honda_bosch_canfd = false;
  honda_eps_angle = GET_FLAG(current_safety_param_sp, HONDA_PARAM_SP_EPS_ANGLE);
  honda_e6_seen = false;
  honda_e6_last_cnt = 0U;
  honda_angle_req_prev = false;

  safety_config ret;

  bool enable_nidec_alt = GET_FLAG(param, HONDA_PARAM_NIDEC_ALT);

  honda_nidec_hybrid = GET_FLAG(current_safety_param_sp, HONDA_PARAM_SP_NIDEC_HYBRID);
  enable_gas_interceptor = GET_FLAG(current_safety_param_sp, HONDA_PARAM_GAS_INTERCEPTOR);
  // the gas interceptor is openpilot longitudinal, so it wins if both are set
  honda_nidec_stock_long = GET_FLAG(current_safety_param_sp, HONDA_PARAM_SP_STOCK_LONGITUDINAL) && !enable_gas_interceptor;

  if (honda_eps_angle && !enable_nidec_alt && !enable_gas_interceptor) {
    static const RxCheck honda_nidec_angle_rx_checks[] = {
      HONDA_COMMON_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
      {.msg = {{0x156, 0, 6, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // STEERING_SENSORS
    };
    SET_RX_CHECKS(honda_nidec_angle_rx_checks, ret);
    if (honda_nidec_stock_long) {
      SET_TX_MSGS(HONDA_N_ANGLE_STOCK_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_N_ANGLE_TX_MSGS, ret);
    }
    return ret;
  }

  if (enable_nidec_alt) {
    // For Nidecs with main on signal on an alternate msg (missing 0x326)
    static const RxCheck honda_nidec_alt_rx_checks[] = {
      HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
    };

    SET_RX_CHECKS(honda_nidec_alt_rx_checks, ret);
  } else {
    // Nidec includes BRAKE_COMMAND
    static const RxCheck honda_nidec_common_rx_checks[] = {
      HONDA_COMMON_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
    };

    SET_RX_CHECKS(honda_nidec_common_rx_checks, ret);
  }

  if (honda_nidec_stock_long) {
    SET_TX_MSGS(HONDA_N_STOCK_LONG_TX_MSGS, ret);
  } else {
    SET_TX_MSGS(HONDA_N_TX_MSGS, ret);
  }

  if (enable_gas_interceptor) {
    if (enable_nidec_alt) {
      static const RxCheck honda_nidec_alt_interceptor_rx_checks[] = {
        HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(0)
        {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
        HONDA_GAS_INTERCEPTOR_ADDR_CHECK
      };

      SET_RX_CHECKS(honda_nidec_alt_interceptor_rx_checks, ret);
    } else {
      static const RxCheck honda_nidec_common_interceptor_rx_checks[] = {
        HONDA_COMMON_RX_CHECKS(0)
        {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
        HONDA_GAS_INTERCEPTOR_ADDR_CHECK
      };

      SET_RX_CHECKS(honda_nidec_common_interceptor_rx_checks, ret);
    }

    SET_TX_MSGS(HONDA_N_INTERCEPTOR_TX_MSGS, ret);
  }

  return ret;
}

static safety_config honda_bosch_init(uint16_t param) {
  // Bosch
  static const CanMsg HONDA_BOSCH_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0xE5, 0, 8, .check_relay = true},
    {0x296, 1, 4, .check_relay = false},
    {0x33D, 0, 5, .check_relay = true},
    {0x33D, 0, 8, .check_relay = true},
    {0x33DA, 0, 5, .check_relay = true},
    {0x33DB, 0, 8, .check_relay = true},
  };

  // Bosch w/ gas and brakes
  static const CanMsg HONDA_BOSCH_LONG_TX_MSGS[] = {
    {0xE4, 1, 5, .check_relay = true},
    {0x1DF, 1, 8, .check_relay = true},
    {0x1EF, 1, 8, .check_relay = false},
    {0x1FA, 1, 8, .check_relay = false},
    {0x30C, 1, 8, .check_relay = false},
    {0x33D, 1, 5, .check_relay = true},
    {0x33D, 1, 8, .check_relay = true},
    {0x33DA, 1, 5, .check_relay = true},
    {0x33DB, 1, 8, .check_relay = true},
    {0x39F, 1, 8, .check_relay = false},
    {0x18DAB0F1, 1, 8, .check_relay = false},
  };

  // Bosch radarless
  static const CanMsg HONDA_RADARLESS_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x296, 2, 4, .check_relay = false},
    {0x33D, 0, 8, .check_relay = true},
  };

  // Bosch radarless w/ gas and brakes
  static const CanMsg HONDA_RADARLESS_LONG_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x33D, 0, 8, .check_relay = true},
    {0x1C8, 0, 8, .check_relay = true},
    {0x30C, 0, 8, .check_relay = true},
  };

  static const CanMsg HONDA_CANFD_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x296, 0, 4, .check_relay = false},
    {0x33D, 0, 8, .check_relay = true},
  };

  const uint16_t HONDA_PARAM_ALT_BRAKE = 1;
  const uint16_t HONDA_PARAM_RADARLESS = 8;
  const uint16_t HONDA_PARAM_BOSCH_CANFD = 16;

  // Bosch radarless has the powertrain bus on bus 0
  static const RxCheck honda_bosch_pt0_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(0)
  };

  static const RxCheck honda_bosch_pt0_alt_brake_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(0)
    HONDA_ALT_BRAKE_ADDR_CHECK(0)
  };

  // Bosch has powertrain on bus 1, verified 0x1A6 does not exist
  static const RxCheck honda_bosch_pt1_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
  };

  static const RxCheck honda_bosch_pt1_alt_brake_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ALT_BRAKE_ADDR_CHECK(1)
  };

  honda_hw = HONDA_BOSCH;
  honda_brake_switch_prev = false;
  honda_bosch_radarless = GET_FLAG(param, HONDA_PARAM_RADARLESS);
  honda_bosch_canfd = GET_FLAG(param, HONDA_PARAM_BOSCH_CANFD);
  honda_nidec_stock_long = false;
  honda_eps_angle = false;
  honda_e6_seen = false;
  honda_e6_last_cnt = 0U;
  honda_angle_req_prev = false;
  // Checking for alternate brake override from safety parameter
  honda_alt_brake_msg = GET_FLAG(param, HONDA_PARAM_ALT_BRAKE);

  // radar disabled so allow gas/brakes
#ifdef ALLOW_DEBUG
  const uint16_t HONDA_PARAM_BOSCH_LONG = 2;
  honda_bosch_long = GET_FLAG(param, HONDA_PARAM_BOSCH_LONG);
#endif

  safety_config ret;
  if (honda_bosch_radarless || honda_bosch_canfd) {
    if (honda_alt_brake_msg) {
      SET_RX_CHECKS(honda_bosch_pt0_alt_brake_rx_checks, ret);
    } else {
      SET_RX_CHECKS(honda_bosch_pt0_rx_checks, ret);
    }
  } else {
   if (honda_alt_brake_msg) {
     SET_RX_CHECKS(honda_bosch_pt1_alt_brake_rx_checks, ret);
   } else {
     SET_RX_CHECKS(honda_bosch_pt1_rx_checks, ret);
   }
  }

  if (honda_bosch_radarless) {
    if (honda_bosch_long) {
      SET_TX_MSGS(HONDA_RADARLESS_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_RADARLESS_TX_MSGS, ret);
    }
  } else if (honda_bosch_canfd) {
    SET_TX_MSGS(HONDA_CANFD_TX_MSGS, ret);
  } else {
    if (honda_bosch_long) {
      SET_TX_MSGS(HONDA_BOSCH_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_BOSCH_TX_MSGS, ret);
    }
  }
  return ret;
}

static bool honda_nidec_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == 2) {
    // forwarded if stock AEB is active
    bool is_brake_msg = addr == 0x1FA;
    // with stock longitudinal, the stock ACC module's brake command always goes through
    block_msg = is_brake_msg && !honda_fwd_brake && !honda_nidec_stock_long;
    // v9: never forward camera-side 0xE6 onto bus 0 EPS!
    if (honda_eps_angle && (addr == 0xE6)) {
      block_msg = true;
    }
  }

  return block_msg;
}

const safety_hooks honda_nidec_hooks = {
  .init = honda_nidec_init,
  .rx = honda_rx_hook,
  .tx = honda_tx_hook,
  .fwd = honda_nidec_fwd_hook,
  .get_counter = honda_get_counter,
  .get_checksum = honda_get_checksum,
  .compute_checksum = honda_compute_checksum,
};

const safety_hooks honda_bosch_hooks = {
  .init = honda_bosch_init,
  .rx = honda_rx_hook,
  .tx = honda_tx_hook,
  .get_counter = honda_get_counter,
  .get_checksum = honda_get_checksum,
  .compute_checksum = honda_compute_checksum,
};
