#ifndef SAFETY_MODES_VOLVO_H
#define SAFETY_MODES_VOLVO_H

#include "opendbc/safety/declarations.h"

// safetyParam: 0 = CMA (XC40 Recharge), 1 = SPA (S60 Recharge, Polestar 2)
#define VOLVO_FLAG_SPA 1U

// Volvo CAN message addresses shared between CMA and SPA
#define VOLVO_LCA_STEER           0x58U    // TX from VCU1 to PSCM, LCA steering command (0x58)
#define VOLVO_LCA_2               0x69U   // RX from BCM, brake pedal, cruise state
#define VOLVO_SAS                 0x55U    // RX from SAS, steering angle sensor
#define VOLVO_PSCM                0x16U    // RX from PSCM, driver steering input
#define VOLVO_GEAR_POSITION       0x80U   // RX from transmission, gear position
#define VOLVO_DRIVER_INPUT        0x15U
#define VOLVO_LCA_3               0x57U   // TX from VCU1 to PSCM
#define VOLVO_LCA_5               0x67U   // TX LCA_5 message (formerly SPEED_1, contains wheel speeds and LCA signals)
#define VOLVO_SPEED               0x60U   // RX/TX SPEED message
#define VOLVO_SPEED_2             0x68U   // RX
#define VOLVO_0x1a                0x1aU   // RX
#define VOLVO_EGSM                0x45U   // RX from EGSM
#define VOLVO_PSCM_RELATED        0x17U   // RX from PSCM, related messages
#define VOLVO_LCA_4               0x90U   // TX LCA_4 message (PA status spoofing)
#define VOLVO_LCA_6               0x97U   // TX LCA_6 message
#define VOLVO_LCA_7               0x92U   // TX LCA_7 message

// CMA-specific PT bus addresses
#define VOLVO_CMA_BUS1_SPEED          0x70U   // RX vehicle speed
#define VOLVO_CMA_ECM_1               0x250U  // RX accelerator pedal position
#define VOLVO_CMA_BUS1_CRUISE_CONTROL 0x340U  // RX cruise control state

// SPA-specific PT bus addresses
#define VOLVO_SPA_BUS1_SPEED          0x75U   // RX vehicle speed
#define VOLVO_SPA_ECM_1               0x25U   // RX accelerator pedal position
#define VOLVO_SPA_BUS1_CRUISE_CONTROL 0x349U  // RX cruise control state

// SPEED (0x60) is raw counts in the DBC. Measured against GPS ground speed on two
// harnesses: implied LSB 0.0039736 and 0.0039792 m/s.
#define VOLVO_SPEED_TO_MS 0.003977f


// Angle steering. The PSCM steers to LCA_5.LCA_5_STEER (0x67, 50 Hz) while LCA (0x58) enables it
// (LCA_ENABLE_INV == 0) with a torque authority envelope (LCA_STEER_LOOSELY / _INV).
// PSCM_ANGLE_SENSOR and LCA_5_STEER share sign (left positive) and scale.
#define VOLVO_ANGLE_DEG_TO_CAN    (1.0f / 0.05596f)
#define VOLVO_MAX_ANGLE_CAN       9650  // 540 deg rounded to CAN, must match CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX
#define VOLVO_MAX_LCA_AUTHORITY   614   // stock Pilot Assist saturation for LCA_STEER_LOOSELY(_INV)

// CAN bus definitions for Volvo
// Using same naming as carstate.py for consistency: main, pt, party
#define VOLVO_MAIN_BUS    0U  // Bus.main - VCU1 car side
#define VOLVO_PT_BUS      1U  // Bus.pt - VCU1 ECM side (where ECM is)
#define VOLVO_PARTY_BUS   2U  // Bus.party - VCU PSCM/BCM2 side (BCM2, SAS, EGSM, PSCM, where LCA is sent to)

// PT bus addresses depend on the platform (safety_setup.volvo_spa, set by volvo_init from safetyParam)
static uint32_t volvo_ecm_1_addr(void) {
  return safety_setup.volvo_spa ? VOLVO_SPA_ECM_1 : VOLVO_CMA_ECM_1;
}

static uint32_t volvo_bus1_cruise_control_addr(void) {
  return safety_setup.volvo_spa ? VOLVO_SPA_BUS1_CRUISE_CONTROL : VOLVO_CMA_BUS1_CRUISE_CONTROL;
}

static void volvo_rx_hook(const CANPacket_t *msg) {
  // Basic vehicle state monitoring - very relaxed implementation

  // Main bus (bus 0) messages
  if (msg->bus == VOLVO_MAIN_BUS) {
    // Update brake pedal and cruise state from BCM2
    if (msg->addr == VOLVO_LCA_2) {
      // DBC: SG_ BRAKE_PEDAL_PRESSED_A : 47|1@0+ (-1,1) - inverted in DBC, so we invert raw bit
      // DBC: SG_ BRAKE_PEDAL_PRESSED_B : 46|1@0+ (1,0) - not inverted
      //bool brake_a = !((msg->data[5] >> 7) & 1U); // Raw bit, active low (DBC inverts it)
      bool brake_b = (msg->data[5] >> 6) & 1U; // Raw bit, active high
      //safety.brake_pressed = brake_a || brake_b;
      safety.brake_pressed = brake_b;
    }

    // Vehicle speed from the main bus, matching carstate.py. The PT bus carries a
    // speed message too, but which car bus lands on PT is harness-dependent and its
    // scaling differs per PT DBC, so both sides read the main bus instead.
    // DBC: SG_ SPEED : 6|15@0+ (1,0) - raw counts, scaled here
    if (msg->addr == VOLVO_SPEED) {
      uint16_t speed_raw = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
      float speed = (float)speed_raw * VOLVO_SPEED_TO_MS;
      safety.vehicle_moving = speed > 0.1f;
      UPDATE_VEHICLE_SPEED(speed);
    }
  }

  // PT bus (bus 1) messages
  if (msg->bus == VOLVO_PT_BUS) {
    if (msg->addr == volvo_ecm_1_addr()) {
      if (!safety_setup.volvo_spa) {
        // CMA: SG_ ACCELERATOR_PEDAL_POS : 31|8@0+ (1,0) [0|255]
        uint8_t gas_pedal_position = msg->data[3];
        safety.gas_pressed = gas_pedal_position > 21U; // 20 baseline + 1 tolerance
      } else {
        // SPA: SG_ ACCELERATOR_PEDAL_POS : 6|15@0+ (0.00390625,0) [0|32767] "%"
        uint16_t gas_raw = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
        safety.gas_pressed = (gas_raw * 0.00390625) > 1.0; // > 1%
      }
    }

    if (msg->addr == volvo_bus1_cruise_control_addr()) {
      bool cruise_enabled;
      if (!safety_setup.volvo_spa) {
        // CMA: SG_ CRUISE_CONTROL_ENABLED : 56|1@0+ and CRUISE_CONTROL_ENABLED_IDLE_TRAFFIC : 57|1@0+
        cruise_enabled = ((msg->data[7] & 1U) || (msg->data[7] & 2U));
      } else {
        // SPA: SG_ CRUISE_CONTROL_SPA_ENABLED : 1|1@0+ (-1,1) — byte 0 bit 1, active low
        cruise_enabled = !((msg->data[0] >> 1) & 1U);
      }
      pcm_cruise_check(cruise_enabled);
    }
  }

  // Party bus (bus 2) messages - BCM2, SAS, PSCM, EGSM
  if (msg->bus == VOLVO_PARTY_BUS) {

    // Update steering angle from SAS - Deprecated: Use PSCM instead
    /*if (msg->addr == VOLVO_SAS) {
      // DBC: SG_ SAS_ANGLE_SENSOR : 6|15@0- (-0.05596,0)
      // carstate.py uses SAS (not PSCM) for steering angle
      // Bit position 6, 15 bits, signed, little endian
      int angle_raw = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
      if (msg->data[0] & 0x80U) {
        angle_raw = -angle_raw;
      }
      update_sample(&angle_meas, angle_raw);
    }*/

    // Update driver steering input and steering angle from PSCM
    if (msg->addr == VOLVO_PSCM) {
      // DBC: SG_ PSCM_ANGLE_SENSOR : 6|15@0- (0.05596,0), matches carstate.py steeringAngleDeg
      int angle_meas_new = to_signed(((msg->data[0] & 0x7FU) << 8) | msg->data[1], 15);
      update_sample(&safety.angle_meas, angle_meas_new);

      // DBC: SG_ DRIVER_INPUT_DEVIATION : 47|8@0- (1,0)
      // carstate.py uses abs(DRIVER_INPUT_DEVIATION) for steering torque and pressed detection
      // Bit position 47, 8 bits, signed
      int driver_input = msg->data[5];
      update_sample(&safety.torque_driver, driver_input);
    }
  }
}

static bool volvo_tx_hook(const CANPacket_t *msg) {
  // Panda's 2.735 m wheelbase, 15.8 ratio vehicle model. Must match get_safety_CP() in carcontroller.py
  const AngleSteeringParams VOLVO_STEERING_PARAMS_SPA = {
    .slip_factor = -0.0006132659382944142f,  // calc_slip_factor(VM) for POLESTAR_2
    .steer_ratio = 15.8f,
    .wheelbase = 2.735f,
  };
  const AngleSteeringParams VOLVO_STEERING_PARAMS_CMA = {
    .slip_factor = -0.0006207558981796339f,  // calc_slip_factor(VM) for VOLVO_XC40_RECHARGE
    .steer_ratio = 15.8f,
    .wheelbase = 2.702f,
  };
  const AngleSteeringLimits VOLVO_STEERING_LIMITS = {
    .max_angle = VOLVO_MAX_ANGLE_CAN,
    .angle_deg_to_can = VOLVO_ANGLE_DEG_TO_CAN,
    .frequency = 50U,  // LCA_5
  };

  bool tx = true;

  // LCA: enables PSCM angle control and sets its torque authority envelope
  if (msg->addr == VOLVO_LCA_STEER) {
    // LCA message flows: VCU1 (main bus) -> PSCM (party bus)
    // We're acting as VCU1, so we send LCA message to party bus (bus 2)
    if (msg->bus != VOLVO_PARTY_BUS) {
      tx = false;  // Wrong bus
    }

    // DBC: SG_ LCA_STEER_LOOSELY : 2|11@0-, SG_ LCA_ENABLE_INV : 3|1@0+, SG_ LCA_STEER_LOOSELY_INV : 18|11@0-
    int authority_pos = to_signed(((msg->data[0] & 0x07U) << 8) | msg->data[1], 11);
    int authority_neg = to_signed(((msg->data[2] & 0x07U) << 8) | msg->data[3], 11);
    bool lca_enable_inv = GET_BIT(msg, 3U);
    bool lca_active = !lca_enable_inv || (authority_pos != 0) || (authority_neg != 0);

    // Steering may only be requested while controls are allowed
    if (lca_active && !safety.controls_allowed) {
      tx = false;
    }

    // Authority envelope may not exceed stock saturation
    if (safety_max_limit_check(authority_pos, VOLVO_MAX_LCA_AUTHORITY, -VOLVO_MAX_LCA_AUTHORITY) ||
        safety_max_limit_check(authority_neg, VOLVO_MAX_LCA_AUTHORITY, -VOLVO_MAX_LCA_AUTHORITY)) {
      tx = false;
    }

    // Only an LCA that reaches the PSCM changes its state: after a blocked LCA it keeps the last one
    // it received, so angle checks stay on until a disabled LCA is sent
    if (tx) {
      safety.volvo_lca_active = lca_active;
    }
  }

  // LCA_5: angle command, limited to ISO lateral accel and jerk while LCA is active
  if (msg->addr == VOLVO_LCA_5) {
    // DBC: SG_ LCA_5_STEER : 54|15@0- (0.05596,0)
    int desired_angle = to_signed(((msg->data[6] & 0x7FU) << 8) | msg->data[7], 15);

    if (safety.volvo_lca_active) {
      const AngleSteeringParams params = safety_setup.volvo_spa ? VOLVO_STEERING_PARAMS_SPA : VOLVO_STEERING_PARAMS_CMA;
      // checks controls allowed, lateral accel and jerk, and message rate
      if (steer_angle_cmd_checks_vm(desired_angle, true, VOLVO_STEERING_LIMITS, params)) {
        tx = false;
      }
      // PSCM limit, which applies below ~25 km/h where lateral accel allows more
      if (safety_max_limit_check(desired_angle, VOLVO_STEERING_LIMITS.max_angle, -VOLVO_STEERING_LIMITS.max_angle)) {
        tx = false;
        safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -VOLVO_STEERING_LIMITS.max_angle,
                                                     VOLVO_STEERING_LIMITS.max_angle);
      }
    } else {
      // Not steering: the PSCM ignores LCA_5_STEER, which openpilot relays from stock (a fixed
      // 0x3A00 / 830.9 deg in logs). Start the next active command's rate limit from the measured angle.
      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -VOLVO_STEERING_LIMITS.max_angle,
                                                   VOLVO_STEERING_LIMITS.max_angle);
    }
  }

  if (msg->addr == VOLVO_PSCM) {
    // PSCM message: we relay from party bus (bus 2) to main bus (bus 0)
    // So we TX on main bus (bus 0)
    if (msg->bus != VOLVO_MAIN_BUS) {
      tx = false;  // Wrong bus
    }
  }

  if (msg->addr == VOLVO_DRIVER_INPUT) {
    // Driver input message: we relay from party bus (bus 2) to main bus (bus 0)
    // So we TX on main bus (bus 0)
    if (msg->bus != VOLVO_MAIN_BUS) {
      tx = false;  // Wrong bus
    }
  }

  if (msg->addr == VOLVO_SAS) {
    // SAS message: we relay from party bus (bus 2) to main bus (bus 0)
    // So we TX on main bus (bus 0)
    if (msg->bus != VOLVO_MAIN_BUS) {
      tx = false;  // Wrong bus
    }
  }

  if (msg->addr == VOLVO_LCA_2) {
    // LCA_2 -> PSCM
    if (msg->bus != VOLVO_PARTY_BUS) {
      tx = false;  // Wrong bus
    }
  }

  return tx;
}

static safety_config volvo_init(uint16_t param) {
  safety_setup.volvo_spa = GET_FLAG(param, VOLVO_FLAG_SPA);

  // Define allowed TX messages - very permissive
  static const CanMsg VOLVO_TX_MSGS[] = {
    {VOLVO_LCA_STEER, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA steering command to party bus
    {VOLVO_PSCM, VOLVO_MAIN_BUS, 8, .check_relay = true},  // PSCM message sent to main bus (relay from party bus)
    {VOLVO_LCA_3, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_3 message sent to party bus
    {VOLVO_LCA_2, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_2 message sent to party bus (spoof PILOT_ASSIST_ENGAGED for PSCM)
    {VOLVO_LCA_4, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_4 message sent to party bus (spoof LCA_ENABLE for PA state)
    {VOLVO_LCA_5, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_5 message sent to party bus (wheel speeds + LCA signals)
    {VOLVO_LCA_6, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_6 message sent to party bus
    {VOLVO_LCA_7, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_7 message sent to party bus
    //{VOLVO_SPEED, VOLVO_PARTY_BUS, 8, .check_relay = true},  // SPEED message sent to main bus
    //{VOLVO_SPEED_2, VOLVO_PARTY_BUS, 8, .check_relay = true},  // SPEED_2 message sent to main bus
    //{VOLVO_0x1a, VOLVO_PARTY_BUS, 8, .check_relay = true},  // 0x1a message sent to main bus
    //{VOLVO_GEAR_POSITION, VOLVO_PARTY_BUS, 8, .check_relay = true},  // GEAR_POSITION message sent from main to party bus
    //{VOLVO_EGSM, VOLVO_MAIN_BUS, 8, .check_relay = true},  // EGSM message sent from party to main bus
    {VOLVO_PSCM_RELATED, VOLVO_MAIN_BUS, 8, .check_relay = true},  // PSCM_RELATED message sent to party bus
  };

  // Define RX checks - PT bus addresses depend on CMA vs SPA
  // Capped at MAX_RX_CHECKS (12): presence-only checks for LCA_6, LCA_7, SPEED_2, EGSM and PSCM_RELATED were dropped
  static const RxCheck volvo_rx_checks_cma[] = {
    {.msg = {{VOLVO_GEAR_POSITION, VOLVO_MAIN_BUS, 8, 40U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_2, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_4, VOLVO_MAIN_BUS, 8, 29U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SAS, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_PSCM, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_DRIVER_INPUT, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_CMA_ECM_1, VOLVO_PT_BUS, 8, 17U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_STEER, VOLVO_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_CMA_BUS1_CRUISE_CONTROL, VOLVO_PT_BUS, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_3, VOLVO_MAIN_BUS, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_5, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPEED, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const RxCheck volvo_rx_checks_spa[] = {
    {.msg = {{VOLVO_GEAR_POSITION, VOLVO_MAIN_BUS, 8, 40U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_2, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_4, VOLVO_MAIN_BUS, 8, 29U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SAS, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_PSCM, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_DRIVER_INPUT, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPA_ECM_1, VOLVO_PT_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_STEER, VOLVO_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPA_BUS1_CRUISE_CONTROL, VOLVO_PT_BUS, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_3, VOLVO_MAIN_BUS, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_5, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPEED, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  safety_config ret = BUILD_SAFETY_CFG(volvo_rx_checks_cma, VOLVO_TX_MSGS);
  if (safety_setup.volvo_spa) {
    ret = BUILD_SAFETY_CFG(volvo_rx_checks_spa, VOLVO_TX_MSGS);
  }
  return ret;
}

static const safety_hooks volvo_hooks = {
  .init = volvo_init,
  .rx = volvo_rx_hook,
  .tx = volvo_tx_hook,
  // No custom fwd hook - stock LCA always blocked by .check_relay = true
};

#endif  // SAFETY_MODES_VOLVO_H
