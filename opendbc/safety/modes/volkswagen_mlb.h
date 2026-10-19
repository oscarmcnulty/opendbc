#ifndef SAFETY_MODES_VOLKSWAGEN_MLB_H
#define SAFETY_MODES_VOLKSWAGEN_MLB_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/volkswagen_common.h"

static uint32_t volkswagen_mlb_compute_checksum(const CANPacket_t *msg) {
  // XOR checksum seeded with the CAN address high byte XOR low byte, except LH_EPS_03 which uses the CRC8H2F MQB/MEB checksum.
  // This only covers messages used in safety. Full reference python implementation is in opendbc/car/volkswagen/
  uint32_t result;

  if (msg->addr == MSG_LH_EPS_03) {
    result = volkswagen_mxb_compute_crc(msg);
  } else {
    uint8_t seed = (uint8_t)(((msg->addr >> 8) & 0xFFU) ^ (msg->addr & 0xFFU));
    result = volkswagen_xor_checksum(msg, 0U, seed);
  }
  return result;
}

static safety_config volkswagen_mlb_init(uint16_t param) {
  // Transmit of LS_01 is allowed on bus 0 and 2 to keep compatibility with gateway and camera integration
  static const CanMsg VOLKSWAGEN_MLB_STOCK_TX_MSGS[] = {
    {MSG_HCA_01, 0, 8, .check_relay = true},
    {MSG_LDW_02, 0, 8, .check_relay = true},
    {MSG_LS_01, 0, 4, .check_relay = false},
    {MSG_LS_01, 2, 4, .check_relay = false},
    // Experimental ACC-radar diagnostic poller (tp20diag.py): TP2.0 channel setup + channel
    // data (params/keepalive/ack/measuring-block reads) on bus 2 only. check_relay=false.
    // Read-only KWP diagnostics (0x21 measuring blocks); no writes.
    {MSG_TP20_ACC_SETUP, 2, 7, .check_relay = false},
    {MSG_TP20_ACC_CHAN, 2, 6, .check_relay = false},   // params (A0 ...)
    {MSG_TP20_ACC_CHAN, 2, 1, .check_relay = false},   // keepalive (A3) / ack (Bx)
    {MSG_TP20_ACC_CHAN, 2, 5, .check_relay = false},   // measuring-block read (1x 00 02 21 NN)
  };

  static const CanMsg VOLKSWAGEN_MLB_LONG_TX_MSGS[] = {
    {MSG_HCA_01, 0, 8, .check_relay = true},
    {MSG_LS_01, 0, 4, .check_relay = false},
    {MSG_LS_01, 2, 4, .check_relay = false},
    {MSG_LDW_02, 0, 8, .check_relay = true},
    {MSG_ACC_02, 0, 8, .check_relay = true},
    {MSG_ACC_01, 0, 8, .check_relay = true},
    {MSG_ACC_05, 0, 8, .check_relay = true},
    // ACC_05 on bus 2 (camera / non-engine side): streamed to the secondary EPB-relay panda, which
    // taps that side. check_relay=false -> not part of stock-ACC relay arbitration; forwarding is
    // unchanged (the bus-0 check_relay entry still blocks a bus-2 ACC_05 from reaching the engine).
    {MSG_ACC_05, 2, 8, .check_relay = false},
    // Experimental ACC-radar diagnostic poller (tp20diag.py): TP2.0 channel setup + channel
    // data (params/keepalive/ack/measuring-block reads) on bus 2 only. check_relay=false.
    // Read-only KWP diagnostics (0x21 measuring blocks); no writes.
    {MSG_TP20_ACC_SETUP, 2, 7, .check_relay = false},
    {MSG_TP20_ACC_CHAN, 2, 6, .check_relay = false},   // params (A0 ...)
    {MSG_TP20_ACC_CHAN, 2, 1, .check_relay = false},   // keepalive (A3) / ack (Bx)
    {MSG_TP20_ACC_CHAN, 2, 5, .check_relay = false},   // measuring-block read (1x 00 02 21 NN)
  };

  static const RxCheck volkswagen_mlb_rx_checks[] = {
    {.msg = {{MSG_ESP_03, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_LH_EPS_03, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_ESP_05, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_TSK_04, 1, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_MOTOR_03, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_LS_01, 0, 4, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_ACC_02, 2, 8, 16U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  volkswagen_common_init();

#ifdef ALLOW_DEBUG
  safety_setup.volkswagen_longitudinal = GET_FLAG(param, FLAG_VOLKSWAGEN_LONG_CONTROL);
#else
  SAFETY_UNUSED(param);
#endif

  return safety_setup.volkswagen_longitudinal ? BUILD_SAFETY_CFG(volkswagen_mlb_rx_checks, VOLKSWAGEN_MLB_LONG_TX_MSGS) : \
                                   BUILD_SAFETY_CFG(volkswagen_mlb_rx_checks, VOLKSWAGEN_MLB_STOCK_TX_MSGS);
}

static void volkswagen_mlb_rx_hook(const CANPacket_t *msg) {
  // Check all wheel speeds for any movement
  // Signals: ESP_03.ESP_[VL|VR|HL|HR]_Radgeschw
  if (msg_matches(msg, MSG_ESP_03, 0U)) {
    uint32_t speed = 0;
    speed += GET_BYTES_LE(msg, 2, 2) & 0xFFFU;   // FL
    speed += GET_BYTES_LE(msg, 3, 2) >> 4;       // FR
    speed += GET_BYTES_LE(msg, 5, 2) & 0xFFFU;   // RL
    speed += GET_BYTES_LE(msg, 6, 2) >> 4;       // RR
    safety.vehicle_moving = speed > 0U;
  }

  // Update driver input torque
  if (msg_matches(msg, MSG_LH_EPS_03, 0U)) {
    update_sample(&safety.torque_driver, volkswagen_mlb_mqb_driver_input_torque(msg));
  }

  if (msg_matches(msg, MSG_LS_01, 0U)) {
    // If using openpilot longitudinal, enter controls on falling edge of Set or Resume with main switch on
    // Signal: LS_01.LS_Tip_Setzen
    // Signal: LS_01.LS_Tip_Wiederaufnahme
    if (safety_setup.volkswagen_longitudinal) {
      bool set_button = GET_BIT(msg, 16U);
      bool resume_button = GET_BIT(msg, 19U);
      if ((safety.volkswagen_set_button_prev && !set_button) ||
          (safety.volkswagen_resume_button_prev && !resume_button)) {
        // LS_Hauptschalter
        if (GET_BIT(msg, 12U)) {
          enter_controls();
        } else {
          exit_controls();
        }
      }
      safety.volkswagen_set_button_prev = set_button;
      safety.volkswagen_resume_button_prev = resume_button;
    }
    // Always exit controls on rising edge of Cancel
    // Signal: LS_01.LS_Abbrechen
    if (GET_BIT(msg, 13U)) {
      exit_controls();
    }
  }

  // Signal: Motor_03.MO_Fahrpedalrohwert_01
  // Signal: Motor_03.MO_BLS (bit 34)
  if (msg_matches(msg, MSG_MOTOR_03, 0U)) {
    safety.gas_pressed = msg->data[6] != 0U;
    safety.volkswagen_brake_pedal_switch = GET_BIT(msg, 34U);
  }

  if (msg_matches(msg, MSG_ESP_05, 0U)) {
    safety.volkswagen_brake_pressure_detected = GET_BIT(msg, 26U);
  }

  safety.brake_pressed = safety.volkswagen_brake_pedal_switch || safety.volkswagen_brake_pressure_detected;

  if (msg_matches(msg, MSG_TSK_04, 1U)) {
    // When using stock ACC, enter controls on rising edge of stock ACC engage, exit on disengage
    // Signal: TSK_04.TSK_Status_GRA_ACC_02
    uint8_t acc_status = msg->data[7] >> 6;
    bool cruise_engaged = (acc_status == 1U) || (acc_status == 2U);

    if (!safety_setup.volkswagen_longitudinal) {
      pcm_cruise_check(cruise_engaged);
    }
  }
}

static bool volkswagen_mlb_tx_hook(const CANPacket_t *msg) {
  // lateral limits
  const TorqueSteeringLimits VOLKSWAGEN_MLB_STEERING_LIMITS = {
    .max_torque = 300,             // 3.0 Nm (EPS side max of 3.0Nm with fault if violated)
    .max_rt_delta = 169,           // 10 max rate up * 50Hz send rate * 250000 RT interval / 1000000 = 112.5 ; 112.5 * 1.5 for safety pad = 168.75
    .max_rate_up = 9,              // 5.0 Nm/s RoC limit (EPS rack has own soft-limit of 5.0 Nm/s)
    .max_rate_down = 10,           // 5.0 Nm/s RoC limit (EPS rack has own soft-limit of 5.0 Nm/s)
    .driver_torque_allowance = 60,
    .driver_torque_multiplier = 3,
    .type = TorqueDriverLimited,
  };

  // longitudinal limits
  // acceleration in m/s2 * 1000 to avoid floating point math
  // Braking limited to -2.95m/s^2: -3.0 faults the 2014 Audi Q5 ACC ECU (requires ignition cycle to clear)
  const LongitudinalLimits VOLKSWAGEN_MLB_LONG_LIMITS = {
    .max_accel = 2000,
    .min_accel = -2950,
    .inactive_accel = 0,
  };

  bool tx = true;

  // Safety check for HCA_01 Heading Control Assist torque
  if (msg->addr == MSG_HCA_01) {
    int desired_torque = volkswagen_mlb_mqb_steering_control_torque(msg);

    bool steer_req = (msg->data[4] & 0xFU) == 7U;  // HCA_01_Status_HCA, openpilot only sends 7 when steering

    if (steer_torque_cmd_checks(desired_torque, steer_req, VOLKSWAGEN_MLB_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // Safety check for ACC_01 acceleration request
  // To avoid floating point math, scale upward and compare to pre-scaled safety m/s^2 boundaries
  if (msg->addr == MSG_ACC_01) {
    // Signal: ACC_01.ACC_Sollbeschleunigung (acceleration in m/s^2, scale 0.005, offset -7.22)
    int desired_accel = from_offset((GET_BYTES_LE(msg, 3, 2) & 0x7FFU) * 5U, 7220);

    if (longitudinal_accel_checks(desired_accel, VOLKSWAGEN_MLB_LONG_LIMITS)) {
      tx = false;
    }
  }

  // FORCE CANCEL: ensuring that only the cancel button press is sent when controls are off.
  // This avoids unintended engagements while still allowing resume spam
  if ((msg->addr == MSG_LS_01) && !safety.controls_allowed) {
    // disallow resume and set: bits 16 and 19
    if (GET_BIT(msg, 16U) || GET_BIT(msg, 19U)) {
      tx = false;
    }
  }

  return tx;
}

const safety_hooks volkswagen_mlb_hooks = {
  .init = volkswagen_mlb_init,
  .rx = volkswagen_mlb_rx_hook,
  .tx = volkswagen_mlb_tx_hook,
  .get_counter = volkswagen_mxb_get_counter,
  .get_checksum = volkswagen_mxb_get_checksum,
  .compute_checksum = volkswagen_mlb_compute_checksum,
};

#endif  // SAFETY_MODES_VOLKSWAGEN_MLB_H
