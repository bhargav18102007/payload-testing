#ifndef FIRMWARE_CONFIG_H
#define FIRMWARE_CONFIG_H

#include <stdint.h>

// =====================================================
// HARDWARE CONFIGURATION
// ESP32 DevKit V1 / ESP32-WROOM
// =====================================================

// Set this to the ESP32 ADC GPIO physically connected
// to the BioAmp EXG Pill analog output.
// Do not use an unverified pin.
//
// Example format only (NOT a recommendation):
// #define EOG_ADC_GPIO 34
//
// Uncomment and enter your VERIFIED GPIO:
// #define EOG_ADC_GPIO <verified_gpio>

#ifndef EOG_ADC_GPIO
#error "Set EOG_ADC_GPIO in firmware_config.h to the verified BioAmp output GPIO."
#endif

// =====================================================
// SERVO JOINT LIMITS
// =====================================================
//
// These values must be established safely for the actual
// arm mechanics and servo mounting. Do not assume that
// every servo can safely travel from 0 to 180 degrees.
//
// Enter verified limits in degrees for each joint.
// The values below intentionally remain undefined until
// the mechanical range of each joint has been checked.

#ifndef BASE_MIN_DEG
#error "Define BASE_MIN_DEG after verifying the base joint range."
#endif
#ifndef BASE_MAX_DEG
#error "Define BASE_MAX_DEG after verifying the base joint range."
#endif

#ifndef SHOULDER_MIN_DEG
#error "Define SHOULDER_MIN_DEG after verifying the shoulder joint range."
#endif
#ifndef SHOULDER_MAX_DEG
#error "Define SHOULDER_MAX_DEG after verifying the shoulder joint range."
#endif

#ifndef ELBOW_MIN_DEG
#error "Define ELBOW_MIN_DEG after verifying the elbow joint range."
#endif
#ifndef ELBOW_MAX_DEG
#error "Define ELBOW_MAX_DEG after verifying the elbow joint range."
#endif

#ifndef WRIST_MIN_DEG
#error "Define WRIST_MIN_DEG after verifying the wrist joint range."
#endif
#ifndef WRIST_MAX_DEG
#error "Define WRIST_MAX_DEG after verifying the wrist joint range."
#endif

#ifndef WRIST_ROLL_MIN_DEG
#error "Define WRIST_ROLL_MIN_DEG after verifying the wrist-roll joint range."
#endif
#ifndef WRIST_ROLL_MAX_DEG
#error "Define WRIST_ROLL_MAX_DEG after verifying the wrist-roll joint range."
#endif

#ifndef GRIPPER_MIN_DEG
#error "Define GRIPPER_MIN_DEG after verifying the gripper range."
#endif
#ifndef GRIPPER_MAX_DEG
#error "Define GRIPPER_MAX_DEG after verifying the gripper range."
#endif

// =====================================================
// COMPILE-TIME RANGE VALIDATION
// =====================================================

#if (BASE_MIN_DEG < 0) || (BASE_MAX_DEG > 180) || (BASE_MIN_DEG >= BASE_MAX_DEG)
#error "Invalid base joint limits."
#endif

#if (SHOULDER_MIN_DEG < 0) || (SHOULDER_MAX_DEG > 180) || (SHOULDER_MIN_DEG >= SHOULDER_MAX_DEG)
#error "Invalid shoulder joint limits."
#endif

#if (ELBOW_MIN_DEG < 0) || (ELBOW_MAX_DEG > 180) || (ELBOW_MIN_DEG >= ELBOW_MAX_DEG)
#error "Invalid elbow joint limits."
#endif

#if (WRIST_MIN_DEG < 0) || (WRIST_MAX_DEG > 180) || (WRIST_MIN_DEG >= WRIST_MAX_DEG)
#error "Invalid wrist joint limits."
#endif

#if (WRIST_ROLL_MIN_DEG < 0) || (WRIST_ROLL_MAX_DEG > 180) || (WRIST_ROLL_MIN_DEG >= WRIST_ROLL_MAX_DEG)
#error "Invalid wrist-roll joint limits."
#endif

#if (GRIPPER_MIN_DEG < 0) || (GRIPPER_MAX_DEG > 180) || (GRIPPER_MIN_DEG >= GRIPPER_MAX_DEG)
#error "Invalid gripper joint limits."
#endif

#endif // FIRMWARE_CONFIG_H
