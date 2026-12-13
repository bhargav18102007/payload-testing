#ifndef SAFETY_MANAGER_H
#define SAFETY_MANAGER_H

#include <stddef.h>
#include "system_types.h"

namespace safety_manager {

// Validate and store the configured joint limits.
bool begin(
    const app::JointLimits* limits,
    size_t count
);

// Check every requested joint angle against its configured limits.
bool validate(const app::RobotCommand& command);

// Software inhibit: reject further commands until reset.
// This does not electrically disconnect servo power.
void softwareStop();

// Clear the software inhibit after a valid STOP state.
bool reset();

} // namespace safety_manager

#endif // SAFETY_MANAGER_H
