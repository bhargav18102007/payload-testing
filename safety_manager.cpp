#include "safety_manager.h"

namespace safety_manager {

namespace {

constexpr size_t REQUIRED_JOINT_COUNT = app::JOINT_COUNT;

app::JointLimits configuredLimits[REQUIRED_JOINT_COUNT] = {};
bool initialized = false;
bool stopped = false;

bool limitsAreValid(
    const app::JointLimits* limits,
    size_t count
) {
    if (limits == nullptr || count != REQUIRED_JOINT_COUNT) {
        return false;
    }

    for (size_t i = 0; i < REQUIRED_JOINT_COUNT; ++i) {
        if (limits[i].minimumDegrees >= limits[i].maximumDegrees) {
            return false;
        }

        if (limits[i].maximumDegrees > 180U) {
            return false;
        }
    }

    return true;
}

} // namespace

bool begin(
    const app::JointLimits* limits,
    size_t count
) {
    initialized = false;
    stopped = true;

    if (!limitsAreValid(limits, count)) {
        return false;
    }

    for (size_t i = 0; i < REQUIRED_JOINT_COUNT; ++i) {
        configuredLimits[i] = limits[i];
    }

    initialized = true;

    // Initialization completed; commands may be validated.
    stopped = false;
    return true;
}

bool validate(const app::RobotCommand& command) {
    if (!initialized || stopped) {
        return false;
    }

    for (size_t i = 0; i < REQUIRED_JOINT_COUNT; ++i) {
        const uint16_t angle = command.jointAngles[i];

        if (angle < configuredLimits[i].minimumDegrees ||
            angle > configuredLimits[i].maximumDegrees) {
            return false;
        }
    }

    return true;
}

void softwareStop() {
    stopped = true;
}

bool reset() {
    if (!initialized) {
        return false;
    }

    stopped = false;
    return true;
}

} // namespace safety_manager
