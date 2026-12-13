
/*
 * PROJECT:
 * EOG-Based Hands-Free Robotic Arm Control System
 *
 * FILE:
 * main.cpp
 *
 * TARGET:
 * ESP32 DevKit V1 / ESP32-WROOM
 * Arduino ESP32 Core 3.x
 *
 * HARDWARE:
 * BioAmp EXG Pill v1.0
 * 3 x MG995
 * 3 x SG90
 *
 * PURPOSE:
 * Central firmware coordinator.
 *
 * IMPORTANT:
 * All module interfaces must match the declarations
 * documented at the end of this file.
 */

#include <Arduino.h>
#include <stdint.h>
#include <string.h>

#include "system_types.h"
#include "firmware_config.h"

#include "safety_manager.h"
#include "servo_controller.h"
#include "eog_reader.h"
#include "signal_filter.h"
#include "blink_detector.h"
#include "eye_classifier.h"
#include "command_manager.h"

// =====================================================
// 1. CONFIGURATION
// =====================================================

constexpr uint32_t SERIAL_BAUD_RATE = 115200;

constexpr uint32_t DIAGNOSTIC_INTERVAL_MS = 1000;

constexpr uint32_t COMMAND_CONFIRMATION_TIMEOUT_MS = 3000;

constexpr uint8_t SERIAL_BUFFER_SIZE = 48;

constexpr uint8_t MAX_SERIAL_BYTES_PER_LOOP = 32;

// Servo pins: confirmed project wiring.
constexpr uint8_t SERVO_BASE_PIN       = 18;
constexpr uint8_t SERVO_SHOULDER_PIN   = 19;
constexpr uint8_t SERVO_ELBOW_PIN      = 21;
constexpr uint8_t SERVO_WRIST_PIN      = 22;
constexpr uint8_t SERVO_WRIST_ROLL_PIN = 23;
constexpr uint8_t SERVO_GRIPPER_PIN    = 25;

// EOG_ADC_GPIO and joint limits are defined in
// firmware_config.h only after hardware verification.

constexpr size_t JOINT_COUNT = 6;

// =====================================================
// 2. GLOBAL VARIABLES
// =====================================================

namespace {

app::SystemState systemState =
    app::SystemState::INITIALIZING;

uint32_t lastDiagnosticTime = 0;

bool systemInitialized = false;

bool safetyInitialized = false;
bool servoInitialized = false;
bool commandManagerInitialized = false;

char serialBuffer[SERIAL_BUFFER_SIZE];

uint8_t serialBufferIndex = 0;

bool serialBufferOverflow = false;

// =====================================================
// 3. SERVO CONFIGURATION
// =====================================================

const app::ServoPinMap servoPins = {
    SERVO_BASE_PIN,
    SERVO_SHOULDER_PIN,
    SERVO_ELBOW_PIN,
    SERVO_WRIST_PIN,
    SERVO_WRIST_ROLL_PIN,
    SERVO_GRIPPER_PIN
};

// Joint limits must be configured and verified
// in firmware_config.h before servo operation.

const app::JointLimits jointLimits[JOINT_COUNT] = {
    {BASE_MIN_DEG, BASE_MAX_DEG},
    {SHOULDER_MIN_DEG, SHOULDER_MAX_DEG},
    {ELBOW_MIN_DEG, ELBOW_MAX_DEG},
    {WRIST_MIN_DEG, WRIST_MAX_DEG},
    {WRIST_ROLL_MIN_DEG, WRIST_ROLL_MAX_DEG},
    {GRIPPER_MIN_DEG, GRIPPER_MAX_DEG}
};

// =====================================================
// 4. STATE MANAGEMENT
// =====================================================

bool transitionAllowed(
    app::SystemState current,
    app::SystemState next
) {

    using app::SystemState;

    if (current == next) {
        return true;
    }

    switch (current) {

        case SystemState::INITIALIZING:
            return next == SystemState::READY ||
                   next == SystemState::FAULT;

        case SystemState::READY:
            return next == SystemState::ACQUIRING_EOG ||
                   next == SystemState::STOPPED ||
                   next == SystemState::FAULT;

        case SystemState::ACQUIRING_EOG:
            return next == SystemState::READY ||
                   next == SystemState::MOVEMENT_DETECTED ||
                   next == SystemState::WAITING_FOR_CONFIRMATION ||
                   next == SystemState::EXECUTING_COMMAND ||
                   next == SystemState::STOPPED ||
                   next == SystemState::FAULT;

        case SystemState::MOVEMENT_DETECTED:
            return next == SystemState::WAITING_FOR_CONFIRMATION ||
                   next == SystemState::ACQUIRING_EOG ||
                   next == SystemState::STOPPED ||
                   next == SystemState::FAULT;

        case SystemState::WAITING_FOR_CONFIRMATION:
            return next == SystemState::EXECUTING_COMMAND ||
                   next == SystemState::ACQUIRING_EOG ||
                   next == SystemState::STOPPED ||
                   next == SystemState::FAULT;

        case SystemState::EXECUTING_COMMAND:
            return next == SystemState::ACQUIRING_EOG ||
                   next == SystemState::STOPPED ||
                   next == SystemState::FAULT;

        case SystemState::STOPPED:
            return next == SystemState::READY ||
                   next == SystemState::FAULT;

        case SystemState::FAULT:
        default:
            return false;
    }
}

bool setSystemState(app::SystemState next) {

    if (!transitionAllowed(systemState, next)) {
        return false;
    }

    systemState = next;

    return true;
}

// =====================================================
// 5. FAULT MANAGEMENT
// =====================================================

void enterFault(app::ErrorCode error) {

    systemState = app::SystemState::FAULT;

    if (commandManagerInitialized) {
        command_manager::cancelPending();
    }

    if (safetyInitialized) {
        safety_manager::softwareStop();
    }

    if (servoInitialized) {
        servo_controller::stop();
    }

    Serial.print("ERROR,");
    Serial.println(app::errorName(error));

    Serial.println("STATUS,FAULT");
}

// =====================================================
// 6. SYSTEM INITIALIZATION
// =====================================================

void initializeSystem() {

    systemState = app::SystemState::INITIALIZING;

    Serial.println();
    Serial.println("================================");
    Serial.println(" EOG ROBOTIC ARM SYSTEM");
    Serial.println(" ESP32 INITIALIZATION");
    Serial.println("================================");

    // 1. Safety manager
    if (!safety_manager::begin(
            jointLimits,
            JOINT_COUNT)) {

        enterFault(
            app::ErrorCode::SAFETY_INITIALIZATION_FAILED
        );
        return;
    }

    safetyInitialized = true;

    // 2. Servo controller
    if (!servo_controller::begin(
            servoPins,
            jointLimits,
            JOINT_COUNT)) {

        enterFault(
            app::ErrorCode::SERVO_INITIALIZATION_FAILED
        );
        return;
    }

    servoInitialized = true;

    // 3. EOG reader
    if (!eog_reader::begin(EOG_ADC_GPIO)) {

        enterFault(
            app::ErrorCode::EOG_INITIALIZATION_FAILED
        );
        return;
    }

    // 4. Signal filter
    if (!signal_filter::begin()) {

        enterFault(
            app::ErrorCode::FILTER_INITIALIZATION_FAILED
        );
        return;
    }

    // 5. Blink detector
    if (!blink_detector::begin()) {

        enterFault(
            app::ErrorCode::BLINK_INITIALIZATION_FAILED
        );
        return;
    }

    // 6. Eye classifier
    if (!eye_classifier::begin()) {

        enterFault(
            app::ErrorCode::CLASSIFIER_INITIALIZATION_FAILED
        );
        return;
    }

    // 7. Command manager
    if (!command_manager::begin(
            COMMAND_CONFIRMATION_TIMEOUT_MS)) {

        enterFault(
            app::ErrorCode::COMMAND_MANAGER_INITIALIZATION_FAILED
        );
        return;
    }

    commandManagerInitialized = true;

    // Initial state
    if (!setSystemState(app::SystemState::READY)) {

        enterFault(
            app::ErrorCode::INVALID_STATE_TRANSITION
        );
        return;
    }

    systemInitialized = true;

    Serial.println("INITIALIZATION COMPLETE");
    Serial.println("STATUS,READY");
}

// =====================================================
// 7. SERIAL COMMAND HANDLER
// =====================================================

void handleSerialCommand(const char* command) {

    if (strcmp(command, "CMD,STOP") == 0) {

        command_manager::cancelPending();

        safety_manager::softwareStop();

        servo_controller::stop();

        setSystemState(app::SystemState::STOPPED);

        Serial.println("STATUS,STOPPED");

        return;
    }

    if (strcmp(command, "CMD,RESET") == 0) {

        if (systemState != app::SystemState::STOPPED) {

            Serial.println("ERROR,RESET_REQUIRES_STOPPED");

            return;
        }

        if (!safety_manager::reset()) {

            Serial.println("ERROR,SAFETY_RESET_REJECTED");

            return;
        }

        if (!servo_controller::resume()) {

            enterFault(
                app::ErrorCode::SERVO_RESUME_FAILED
            );

            return;
        }

        command_manager::cancelPending();

        if (!setSystemState(app::SystemState::READY)) {

            enterFault(
                app::ErrorCode::INVALID_STATE_TRANSITION
            );

            return;
        }

        Serial.println("STATUS,READY");

        return;
    }

    if (strcmp(command, "CMD,STATUS") == 0) {

        Serial.print("STATUS,");

        Serial.println(
            app::systemStateName(systemState)
        );

        return;
    }

    Serial.println("ERROR,INVALID_COMMAND");
}

// =====================================================
// 8. NON-BLOCKING SERIAL INPUT
// =====================================================

void processSerialCommands() {

    uint8_t processedBytes = 0;

    while (
        Serial.available() > 0 &&
        processedBytes < MAX_SERIAL_BYTES_PER_LOOP
    ) {

        const char incoming =
            static_cast<char>(Serial.read());

        processedBytes++;

        if (incoming == '\r') {
            continue;
        }

        if (incoming == '\n') {

            if (serialBufferOverflow) {

                Serial.println("ERROR,COMMAND_TOO_LONG");

            } else {

                serialBuffer[serialBufferIndex] = '\0';

                if (serialBufferIndex > 0) {
                    handleSerialCommand(serialBuffer);
                }
            }

            serialBufferIndex = 0;
            serialBufferOverflow = false;

            continue;
        }

        if (serialBufferOverflow) {
            continue;
        }

        if (serialBufferIndex < SERIAL_BUFFER_SIZE - 1) {

            serialBuffer[serialBufferIndex++] = incoming;

        } else {

            serialBufferOverflow = true;
        }
    }
}

// =====================================================
// 9. EOG ACQUISITION AND PROCESSING
// =====================================================

void processEOG() {

    // Start acquisition when the system first enters READY.
    if (systemState == app::SystemState::READY) {

        if (!setSystemState(app::SystemState::ACQUIRING_EOG)) {

            enterFault(
                app::ErrorCode::INVALID_STATE_TRANSITION
            );

            return;
        }
    }

    // EOG processing is valid only while acquiring or waiting
    // for blink confirmation. Do not sample in other states.
    if (
        systemState != app::SystemState::ACQUIRING_EOG &&
        systemState != app::SystemState::WAITING_FOR_CONFIRMATION
    ) {
        return;
    }

    // Schedule sampling at the fixed rate implemented by eog_reader.
    // This prevents reading the ADC as fast as loop() can run.
    if (!eog_reader::sampleDue(micros())) {
        return;
    }

    app::EOGSample rawSample{};

    if (!eog_reader::readSample(rawSample)) {
        return;
    }

    if (!rawSample.valid) {
        return;
    }

    app::ProcessedEOG processedSample{};

    // Signal filtering
    if (!signal_filter::process(
            rawSample,
            processedSample)) {

        enterFault(
            app::ErrorCode::SIGNAL_PROCESSING_FAILED
        );

        return;
    }

    if (!processedSample.valid) {
        return;
    }

    // Detect completed blink event.
    const bool blinkDetected =
        blink_detector::update(
            processedSample,
            rawSample.timestampUs
        );

    if (blinkDetected) {

        Serial.println("EVENT,BLINK");

        command_manager::onBlink(
            rawSample.timestampUs
        );
    }

    // Classify eye movement.
    const app::EyeDirection direction =
        eye_classifier::update(
            processedSample,
            rawSample.timestampUs
        );

    if (direction != app::EyeDirection::NONE) {

        command_manager::onMovement(
            direction,
            rawSample.timestampUs
        );

        Serial.print("EVENT,");

        Serial.println(
            app::eyeDirectionName(direction)
        );
    }

    // Update confirmation and timeout logic after each valid sample.
    const app::CommandStatus commandStatus =
        command_manager::update(millis());

    if (commandStatus == app::CommandStatus::TIMED_OUT) {

        Serial.println("ERROR,CONFIRMATION_TIMEOUT");

        command_manager::cancelPending();

        if (systemState == app::SystemState::WAITING_FOR_CONFIRMATION) {
            setSystemState(app::SystemState::ACQUIRING_EOG);
        }

        return;
    }

    if (command_manager::hasPending()) {

        if (systemState == app::SystemState::ACQUIRING_EOG) {

            if (!setSystemState(
                    app::SystemState::WAITING_FOR_CONFIRMATION)) {

                enterFault(
                    app::ErrorCode::INVALID_STATE_TRANSITION
                );

                return;
            }
        }
    }
}

// =====================================================
// 10. APPROVED COMMAND EXECUTION
// =====================================================

void executeApprovedCommand() {

    if (systemState == app::SystemState::FAULT ||
        systemState == app::SystemState::STOPPED) {
        return;
    }

    app::RobotCommand approvedCommand{};

    // Only a blink-confirmed command can be retrieved.
    if (!command_manager::takeApproved(approvedCommand)) {
        return;
    }

    // Validate the complete joint command.
    if (!safety_manager::validate(approvedCommand)) {

        Serial.println("ERROR,SAFETY_VALIDATION_FAILED");

        return;
    }

    if (!setSystemState(
            app::SystemState::EXECUTING_COMMAND)) {

        enterFault(
            app::ErrorCode::INVALID_STATE_TRANSITION
        );

        return;
    }

    // Start non-blocking servo movement.
    if (!servo_controller::moveTo(approvedCommand)) {

        enterFault(
            app::ErrorCode::SERVO_COMMAND_FAILED
        );

        return;
    }

    Serial.println("EVENT,COMMAND_EXECUTED");
}

// =====================================================
// 11. SERVO CONTROLLER UPDATE
// =====================================================

void updateServos() {

    if (systemState == app::SystemState::STOPPED ||
        systemState == app::SystemState::FAULT) {
        return;
    }

    if (!servo_controller::update(millis())) {

        enterFault(
            app::ErrorCode::SERVO_RUNTIME_FAILED
        );

        return;
    }

    if (
        systemState == app::SystemState::EXECUTING_COMMAND &&
        !servo_controller::isMoving()
    ) {

        setSystemState(
            app::SystemState::ACQUIRING_EOG
        );
    }
}

// =====================================================
// 12. DIAGNOSTICS
// =====================================================

void updateDiagnostics() {

    const uint32_t now = millis();

    if (
        static_cast<uint32_t>(
            now - lastDiagnosticTime
        ) < DIAGNOSTIC_INTERVAL_MS
    ) {
        return;
    }

    lastDiagnosticTime = now;

    Serial.print("STATUS,");

    Serial.println(
        app::systemStateName(systemState)
    );
}

// =====================================================
// 13. MAIN SYSTEM UPDATE
// =====================================================

void updateSystem() {

    // Always handle STOP/RESET/STATUS before normal processing.
    processSerialCommands();

    // STOP and FAULT block all normal EOG and servo activity.
    if (
        systemState == app::SystemState::FAULT ||
        systemState == app::SystemState::STOPPED
    ) {
        updateDiagnostics();
        return;
    }

    // processEOG() moves READY -> ACQUIRING_EOG and only
    // processes samples when the fixed-rate scheduler says one is due.
    processEOG();

    // A processing error or STOP command may have changed the state.
    if (
        systemState == app::SystemState::FAULT ||
        systemState == app::SystemState::STOPPED
    ) {
        updateDiagnostics();
        return;
    }

    // Execute only commands released by the blink-confirmation manager.
    executeApprovedCommand();

    if (
        systemState == app::SystemState::FAULT ||
        systemState == app::SystemState::STOPPED
    ) {
        updateDiagnostics();
        return;
    }

    // Keep servo updates independent of EOG sample timing.
    updateServos();

    updateDiagnostics();
}

} // namespace

// =====================================================
// 14. ARDUINO SETUP
// =====================================================

void setup() {

    Serial.begin(SERIAL_BAUD_RATE);

    initializeSystem();
}

// =====================================================
// 15. ARDUINO LOOP
// =====================================================

void loop() {

    if (!systemInitialized) {

        updateDiagnostics();

        return;
    }

    updateSystem();
}

// =====================================================
// END OF MAIN.CPP
// =====================================================
