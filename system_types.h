#ifndef SYSTEM_TYPES_H
#define SYSTEM_TYPES_H

#include <stdint.h>
#include <stddef.h>

namespace app {

// =====================================================
// SYSTEM STATES
// =====================================================

enum class SystemState : uint8_t {
    INITIALIZING = 0,
    READY,
    ACQUIRING_EOG,
    MOVEMENT_DETECTED,
    WAITING_FOR_CONFIRMATION,
    EXECUTING_COMMAND,
    STOPPED,
    FAULT
};

// =====================================================
// CLASSIFIED EYE DIRECTIONS
// =====================================================

enum class EyeDirection : uint8_t {
    NONE = 0,
    LEFT,
    RIGHT,
    UP,
    DOWN
};

// =====================================================
// COMMAND MANAGER STATUS
// =====================================================

enum class CommandStatus : uint8_t {
    IDLE = 0,
    PENDING,
    APPROVED,
    TIMED_OUT,
    CANCELLED
};

// =====================================================
// ERROR CODES
// =====================================================

enum class ErrorCode : uint8_t {
    NONE = 0,
    SAFETY_INITIALIZATION_FAILED,
    SERVO_INITIALIZATION_FAILED,
    EOG_INITIALIZATION_FAILED,
    FILTER_INITIALIZATION_FAILED,
    BLINK_INITIALIZATION_FAILED,
    CLASSIFIER_INITIALIZATION_FAILED,
    COMMAND_MANAGER_INITIALIZATION_FAILED,
    INVALID_STATE_TRANSITION,
    SERVO_RESUME_FAILED,
    SIGNAL_PROCESSING_FAILED,
    SERVO_COMMAND_FAILED,
    SERVO_RUNTIME_FAILED
};

// =====================================================
// HARDWARE CONFIGURATION STRUCTURES
// =====================================================

struct JointLimits {
    uint16_t minimumDegrees;
    uint16_t maximumDegrees;
};

struct ServoPinMap {
    uint8_t base;
    uint8_t shoulder;
    uint8_t elbow;
    uint8_t wrist;
    uint8_t wristRoll;
    uint8_t gripper;
};

// =====================================================
// ROBOT COMMAND
// =====================================================

// Joint order:
// 0 = Base
// 1 = Shoulder
// 2 = Elbow
// 3 = Wrist
// 4 = Wrist roll
// 5 = Gripper
//
// Angles are commanded positions in degrees.
// These are not measured feedback positions.

constexpr size_t JOINT_COUNT = 6;

struct RobotCommand {
    uint16_t jointAngles[JOINT_COUNT];
};

// =====================================================
// EOG DATA STRUCTURES
// =====================================================

struct EOGSample {
    int32_t rawValue;
    uint32_t timestampUs;
    bool valid;
};

struct ProcessedEOG {
    float value;
    uint32_t timestampUs;
    bool valid;
};

// =====================================================
// ENUMERATION NAME HELPERS
// =====================================================

inline const char* systemStateName(SystemState state) {
    switch (state) {
        case SystemState::INITIALIZING:
            return "INITIALIZING";
        case SystemState::READY:
            return "READY";
        case SystemState::ACQUIRING_EOG:
            return "ACQUIRING_EOG";
        case SystemState::MOVEMENT_DETECTED:
            return "MOVEMENT_DETECTED";
        case SystemState::WAITING_FOR_CONFIRMATION:
            return "WAITING_FOR_CONFIRMATION";
        case SystemState::EXECUTING_COMMAND:
            return "EXECUTING_COMMAND";
        case SystemState::STOPPED:
            return "STOPPED";
        case SystemState::FAULT:
            return "FAULT";
        default:
            return "UNKNOWN_STATE";
    }
}

inline const char* eyeDirectionName(EyeDirection direction) {
    switch (direction) {
        case EyeDirection::NONE:
            return "NONE";
        case EyeDirection::LEFT:
            return "LEFT";
        case EyeDirection::RIGHT:
            return "RIGHT";
        case EyeDirection::UP:
            return "UP";
        case EyeDirection::DOWN:
            return "DOWN";
        default:
            return "UNKNOWN_DIRECTION";
    }
}

inline const char* errorName(ErrorCode error) {
    switch (error) {
        case ErrorCode::NONE:
            return "NONE";
        case ErrorCode::SAFETY_INITIALIZATION_FAILED:
            return "SAFETY_INITIALIZATION_FAILED";
        case ErrorCode::SERVO_INITIALIZATION_FAILED:
            return "SERVO_INITIALIZATION_FAILED";
        case ErrorCode::EOG_INITIALIZATION_FAILED:
            return "EOG_INITIALIZATION_FAILED";
        case ErrorCode::FILTER_INITIALIZATION_FAILED:
            return "FILTER_INITIALIZATION_FAILED";
        case ErrorCode::BLINK_INITIALIZATION_FAILED:
            return "BLINK_INITIALIZATION_FAILED";
        case ErrorCode::CLASSIFIER_INITIALIZATION_FAILED:
            return "CLASSIFIER_INITIALIZATION_FAILED";
        case ErrorCode::COMMAND_MANAGER_INITIALIZATION_FAILED:
            return "COMMAND_MANAGER_INITIALIZATION_FAILED";
        case ErrorCode::INVALID_STATE_TRANSITION:
            return "INVALID_STATE_TRANSITION";
        case ErrorCode::SERVO_RESUME_FAILED:
            return "SERVO_RESUME_FAILED";
        case ErrorCode::SIGNAL_PROCESSING_FAILED:
            return "SIGNAL_PROCESSING_FAILED";
        case ErrorCode::SERVO_COMMAND_FAILED:
            return "SERVO_COMMAND_FAILED";
        case ErrorCode::SERVO_RUNTIME_FAILED:
            return "SERVO_RUNTIME_FAILED";
        default:
            return "UNKNOWN_ERROR";
    }
}

} // namespace app

#endif // SYSTEM_TYPES_H
