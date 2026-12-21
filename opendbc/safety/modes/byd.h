#pragma once

#include "opendbc/safety/declarations.h"

// PREVIOUS (timer on any ACC_ON_1 dropout, replaced by the CMD_REQ_ACTIVE_LOW + gas rule below):
// #define BYD_ACC_HOLD_FRAMES 75U
// static uint8_t byd_acc_off_frames = BYD_ACC_HOLD_FRAMES + 1U;

// NEW: frames (0x32E at 50 Hz) to keep controls allowed after the gas pedal is released: 75 = 1.5 s
// Must match GAS_GRACE_FRAMES in car/byd/carstate.py.
#define BYD_GAS_GRACE_FRAMES 75U
static uint8_t byd_frames_since_gas = BYD_GAS_GRACE_FRAMES + 1U;
static bool byd_cruise_engaged = false;

static void byd_rx_hook(const CANPacket_t *msg) {

  if (msg->bus == 0U) {
    // Steering angle: 0.1 deg/LSB, signed
    if (msg->addr == 0x11FU) {
      int angle_meas_new = to_signed((msg->data[1] << 8) | msg->data[0], 16);  // STEER_ANGLE_2
      update_sample(&angle_meas, angle_meas_new);
    }

    // Vehicle speed from WHEEL_SPEEDS (FL and RL, 12-bit, 0.075 kph/LSB)
    if (msg->addr == 0x1F0U) {
      // FL = bits 0..11
      int fl = msg->data[0] | ((msg->data[1] & 0x0FU) << 8);
      // RL = bits 28..39
      int rl = (msg->data[3] >> 4) | (msg->data[4] << 4);
      float speed_kph = ((float)(fl + rl) / 2.0f) * 0.075f;
      vehicle_moving = speed_kph > 0.1f;
      UPDATE_VEHICLE_SPEED(speed_kph * KPH_TO_MS);
    }

    // Brake pressed
    if (msg->addr == 0x242U) {
      brake_pressed = (msg->data[4] >> 5) & 0x1U;   // BRAKE_PRESSED
    }

    // Gas pedal
    if (msg->addr == 0x342U) {
      gas_pressed = msg->data[0] > 0U;              // GAS_PEDAL
    }

    // ORIGINAL cruise state (ACC_HUD_ADAS.ACC_STATE is stuck at 7 on the Shark, so this never engaged):
    // if (msg->addr == 0x32DU) {
    //   // ACC_STATE: 0=OFF, 2=ACC_ON, 3=ACC_ACTIVE, 5=FORCE_ACCEL, 7=ERROR
    //   uint8_t acc_state = (msg->data[2] >> 3) & 0x7U;
    //   bool acc_on = (acc_state == 3U) || (acc_state == 5U);
    //   pcm_cruise_check(acc_on);
    // }

    // NEW cruise state: ACC_CMD.ACC_ON_1 (0x32E, byte 1 bit 1) on bus 0
    // ORIGINAL (ACC_ON_1 drops for ~0.3-3 s around gas pedal presses, which dropped controls_allowed):
    // if (msg->addr == 0x32EU) {
    //   bool acc_on = ((msg->data[1] >> 1) & 0x1U) != 0U;
    //   pcm_cruise_check(acc_on);
    // }

    // PREVIOUS: 1.5 s timer on every ACC_ON_1 dropout
    // if (msg->addr == 0x32EU) {
    //   bool acc_on = ((msg->data[1] >> 1) & 0x1U) != 0U;
    //   if (acc_on) {
    //     byd_acc_off_frames = 0U;
    //   } else if (brake_pressed) {
    //     byd_acc_off_frames = BYD_ACC_HOLD_FRAMES + 1U;  // brake = real cancel, no hold
    //   } else if (byd_acc_off_frames <= BYD_ACC_HOLD_FRAMES) {
    //     byd_acc_off_frames++;
    //   }
    //   pcm_cruise_check(acc_on || (byd_acc_off_frames <= BYD_ACC_HOLD_FRAMES));
    // }

    // NEW (must match car/byd/carstate.py):
    // 1) cruise is on if ACC_ON_1 is set OR the ACC is still actively commanding (CMD_REQ_ACTIVE_LOW, byte 4 bit 4, == 0).
    // 2) the car turns all ACC bits off while the driver presses the gas, so if engaged, stay engaged while the
    //    gas is pressed and for BYD_GAS_GRACE_FRAMES after release. The brake pedal always cancels immediately.
    if (msg->addr == 0x32EU) {
      bool acc_on = ((msg->data[1] >> 1) & 0x1U) != 0U;
      bool acc_cmd_active = ((msg->data[4] >> 4) & 0x1U) == 0U;

      if (gas_pressed) {
        byd_frames_since_gas = 0U;
      } else if (byd_frames_since_gas <= BYD_GAS_GRACE_FRAMES) {
        byd_frames_since_gas++;
      } else {
        // grace expired, stay expired
      }

      if (acc_on || acc_cmd_active) {
        byd_cruise_engaged = true;
      } else if (brake_pressed) {
        byd_cruise_engaged = false;
      } else if (gas_pressed || (byd_frames_since_gas <= BYD_GAS_GRACE_FRAMES)) {
        // driver is overriding with the gas: keep the previous state
      } else {
        byd_cruise_engaged = false;
      }
      pcm_cruise_check(byd_cruise_engaged);
    }
  }
}


static bool byd_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits BYD_STEERING_LIMITS = {
    .max_angle = 3900,  // 390 deg
    .angle_deg_to_can = 10,
    .frequency = 50U,
  };

  // NOTE: based off BYD_ATTO_3 to match openpilot
  const AngleSteeringParams BYD_STEERING_PARAMS = {
    .slip_factor = -0.0005145037471967638,  // calc_slip_factor(VM)
    // ORIGINAL: .steer_ratio = 17.0,
    .steer_ratio = 21.6,  // matches steerRatio in car/byd/values.py (learned on the Shark)
    .wheelbase = 3.26,
  };

  bool tx = true;

  // Steering control: 0.1 deg/LSB, signed
  if (msg->addr == 0x1E2U) {
    int desired_angle = to_signed((msg->data[4] << 8) | msg->data[3], 16);  // STEER_ANGLE
    bool steer_req = ((msg->data[2] >> 5) & 0x1U) != 0U;                    // STEER_REQ

    if (steer_angle_cmd_checks_vm(desired_angle, steer_req, BYD_STEERING_LIMITS, BYD_STEERING_PARAMS)) {
      tx = false;
    }
  }

  return tx;
}

static safety_config byd_init(uint16_t param) {
  SAFETY_UNUSED(param);
  // PREVIOUS: byd_acc_off_frames = BYD_ACC_HOLD_FRAMES + 1U;
  byd_cruise_engaged = false;
  byd_frames_since_gas = BYD_GAS_GRACE_FRAMES + 1U;  // no gas grace active after (re)init

  static const CanMsg BYD_TX_MSGS[] = {
    {0x1E2, 0, 8, .check_relay = true},   // STEERING_MODULE_ADAS (lateral steering command)
    {0x316, 0, 8, .check_relay = true},   // LKAS_HUD_ADAS (dash HUD)
    {0x3B0, 0, 8, .check_relay = false},  // PCM_BUTTONS (cruise cancel button spoof)
  };

  static RxCheck byd_rx_checks[] = {
    {.msg = {{0x11F, 0, 5, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // STEER_MODULE_2 (steering angle)
    {.msg = {{0x1F0, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // WHEEL_SPEEDS (vehicle speed)
    {.msg = {{0x242, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // DRIVE_STATE (brake pressed)
    {.msg = {{0x342, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // PEDAL (gas pressed)
    // ORIGINAL: {.msg = {{0x32D, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ACC_HUD_ADAS (cruise state)
    {.msg = {{0x32E, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ACC_CMD (cruise state, ACC_ON_1)
  };

  return BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS);
}

const safety_hooks byd_hooks = {
  .init = byd_init,
  .rx = byd_rx_hook,
  .tx = byd_tx_hook,
};
