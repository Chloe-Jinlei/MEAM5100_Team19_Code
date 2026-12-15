#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "tof_calibration.h"
#include <VL53L0X.h>  // Arduino Library Manager: VL53L0X by Pololu

// This board owns the sensors. No inter-board ToF transport is implemented.
// VCC=3V3; SDA=21; SCL=22; FRONT XSHUT=13; RIGHT_FRONT=14; RIGHT_MID=27.
// XSHUT is enabled by releasing to INPUT (the carrier supplies its pull-up).
// Raw and individually corrected optical distances are both reported.
namespace RoverTof {
constexpr uint8_t COUNT = 3;
constexpr int SDA_PIN = 21, SCL_PIN = 22;
constexpr uint8_t XSHUT_PINS[COUNT] = {13, 14, 27};
constexpr uint8_t ADDRESSES[COUNT] = {0x30, 0x31, 0x32};
constexpr const char* NAMES[COUNT] = {"FRONT", "RIGHT_FRONT", "RIGHT_MID"};
constexpr uint32_t RETRY_MS = 2000, FRAME_TIMEOUT_MS = 500;
constexpr uint32_t POLL_MS = 10, PRINT_MS = 1000;

enum class State : uint8_t { Waiting, Initializing, Measuring, Ok, NoRange,
                             Timeout, InitFailed, I2cError, BusError, TaskError };
inline const char* stateName(State state) {
    switch (state) {
    case State::Waiting: return "WAITING";
    case State::Initializing: return "INITIALIZING";
    case State::Measuring: return "MEASURING";
    case State::Ok: return "OK";
    case State::NoRange: return "NO_VALID_RANGE";
    case State::Timeout: return "TIMEOUT";
    case State::InitFailed: return "INIT_FAILED";
    case State::I2cError: return "I2C_ERROR";
    case State::BusError: return "BUS_ERROR";
    case State::TaskError: return "TASK_ERROR";
    }
    return "UNKNOWN";
}

struct Reading {
    State state = State::Waiting;
    bool valid = false, hasFrame = false;
    uint16_t rawMm = 0;
    int deviceStatus = -1;
    uint32_t frameAt = 0, attempts = 0, recoveries = 0;
};

// This is an explicit navigation policy input, NOT a valid/far distance.
// Accept only the observed sentinel frames from an otherwise live device:
// internal 4=MSRC no target, 9=phase consistency failure. Phase failure also
// has causes other than distance, so expose unknown clearance and crawl.
inline bool noEchoReading(const Reading& r) {
    return r.hasFrame && !r.valid && r.state == State::NoRange &&
        (r.rawMm == 8190 || r.rawMm == 8191) &&
        (r.deviceStatus == 4 || r.deviceStatus == 9);
}

class Array {
public:
    // Only worker() accesses Wire and sensor objects. HTTP only copies snapshots.
    void worker() {
        for (uint8_t i = 0; i < COUNT; ++i) holdReset(i);
        pause(20);  // Also resets sensors after ESP32-only reset/reflash.
        uint32_t printedAt = millis();
        for (;;) {
            if (!busStarted_) {
                if (!busAttempted_ || millis() - busAttemptAt_ >= RETRY_MS) {
                    busAttempted_ = true;
                    busAttemptAt_ = millis();
                    busStarted_ = Wire.begin(SDA_PIN, SCL_PIN, 100000);
                    if (busStarted_) Wire.setTimeOut(20);
                    else for (uint8_t i = 0; i < COUNT; ++i) {
                        local_[i].state = State::BusError;
                        publish(i);
                    }
                }
            } else {
                // Poll healthy devices before attempting one pending recovery.
                for (uint8_t i = 0; i < COUNT; ++i) if (active_[i]) poll(i);
                for (uint8_t i = 0; i < COUNT; ++i) {
                    if (!active_[i] && (!attempted_[i] || millis() - attemptedAt_[i] >= RETRY_MS)) {
                        start(i);
                        break;  // Healthy sensors get serviced between retries.
                    }
                }
            }
            if (millis() - printedAt >= PRINT_MS) {
                printedAt = millis();
                printReadings();
            }
            pause(POLL_MS);
        }
    }

    void snapshot(Reading (&output)[COUNT]) {
        portENTER_CRITICAL(&mux_);
        for (uint8_t i = 0; i < COUNT; ++i) output[i] = shared_[i];
        portEXIT_CRITICAL(&mux_);
        for (uint8_t i = 0; i < COUNT; ++i) {
            // Even if the worker is busy recovering another sensor, never show
            // an old distance as current. Unsigned subtraction handles wrap.
            if (output[i].hasFrame && millis() - output[i].frameAt >= FRAME_TIMEOUT_MS &&
                (output[i].state == State::Ok || output[i].state == State::NoRange)) {
                output[i].valid = false;
                output[i].state = State::Timeout;
            }
        }
    }

    void taskFailed() {
        portENTER_CRITICAL(&mux_);
        for (uint8_t i = 0; i < COUNT; ++i) {
            shared_[i].valid = false;
            shared_[i].state = State::TaskError;
        }
        portEXIT_CRITICAL(&mux_);
    }

    // JSON contains null for unusable distance/unknown age, not a stale number.
    bool json(char* output, size_t capacity) {
        Reading values[COUNT];
        snapshot(values);
        size_t used = 0;
        for (uint8_t i = 0; i < COUNT; ++i) {
            char mm[16] = "null", age[16] = "null", raw[16] = "null", clearance[16] = "null";
            bool nearFrontLimit = false;
            if (values[i].valid && i == 0) {
                const float gap = frontClearanceMillimeters(correctedMillimeters(i, values[i].rawMm));
                snprintf(clearance, sizeof(clearance), "%.1f", gap);
                nearFrontLimit = gap <= FRONT_WARNING_CLEARANCE_MM;
            }
            if (values[i].valid) snprintf(mm, sizeof(mm), "%.1f", correctedMillimeters(i, values[i].rawMm));
            if (values[i].hasFrame) {
                snprintf(age, sizeof(age), "%lu", static_cast<unsigned long>(millis() - values[i].frameAt));
                snprintf(raw, sizeof(raw), "%u", values[i].rawMm);
            }
            if (used >= capacity) return false;
            const int count = snprintf(output + used, capacity - used,
                "%s{\"name\":\"%s\",\"address\":%u,\"xshut\":%u,\"valid\":%s,"
                "\"mm\":%s,\"rawMm\":%s,\"clearanceMm\":%s,\"nearFrontLimit\":%s,\"calibratedRange\":%s,"
                "\"deviceStatus\":%d,\"noEcho\":%s,\"status\":\"%s\","
                "\"ageMs\":%s,\"attempts\":%lu,\"recoveries\":%lu}",
                i ? "," : "[", NAMES[i], ADDRESSES[i], XSHUT_PINS[i],
                values[i].valid ? "true" : "false", mm, raw, clearance,
                nearFrontLimit ? "true" : "false",
                values[i].valid && inCalibratedSpan(i, values[i].rawMm) ? "true" : "false",
                values[i].deviceStatus, noEchoReading(values[i]) ? "true" : "false",
                stateName(values[i].state), age,
                static_cast<unsigned long>(values[i].attempts),
                static_cast<unsigned long>(values[i].recoveries));
            if (count < 0 || static_cast<size_t>(count) >= capacity - used) return false;
            used += static_cast<size_t>(count);
        }
        if (used + 2 > capacity) return false;
        output[used++] = ']';
        output[used] = '\0';
        return true;
    }

private:
    VL53L0X sensors_[COUNT];
    Reading local_[COUNT], shared_[COUNT];
    bool active_[COUNT] = {}, attempted_[COUNT] = {};
    uint32_t attemptedAt_[COUNT] = {}, lastFrame_[COUNT] = {};
    bool busStarted_ = false, busAttempted_ = false;
    uint32_t busAttemptAt_ = 0;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    static void pause(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
    static void holdReset(uint8_t i) {
        digitalWrite(XSHUT_PINS[i], LOW);
        pinMode(XSHUT_PINS[i], OUTPUT);
    }
    void publish(uint8_t i) {
        portENTER_CRITICAL(&mux_);
        shared_[i] = local_[i];
        portEXIT_CRITICAL(&mux_);
    }
    static bool readBytes(uint8_t address, uint8_t reg, uint8_t* data, size_t length) {
        Wire.beginTransmission(address);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return false;
        const size_t got = Wire.requestFrom(address, length, true);
        if (got != length || Wire.available() < static_cast<int>(length)) {
            while (Wire.available()) Wire.read();
            return false;
        }
        for (size_t i = 0; i < length; ++i) data[i] = static_cast<uint8_t>(Wire.read());
        return true;
    }
    static bool writeByte(uint8_t address, uint8_t reg, uint8_t value) {
        Wire.beginTransmission(address);
        Wire.write(reg);
        Wire.write(value);
        return Wire.endTransmission() == 0;
    }
    void fault(uint8_t i, State state) {
        active_[i] = false;
        local_[i].valid = false;
        local_[i].state = state;
        ++local_[i].recoveries;
        holdReset(i);  // Remove any reset/default-address device from the bus.
        attemptedAt_[i] = millis();
        publish(i);
        Serial0.printf("ToF %s: %s; retry in %lu ms\n", NAMES[i], stateName(state),
                       static_cast<unsigned long>(RETRY_MS));
    }
    void start(uint8_t i) {
        attempted_[i] = true;
        local_[i].valid = false;
        local_[i].hasFrame = false;
        local_[i].deviceStatus = -1;
        local_[i].state = State::Initializing;
        ++local_[i].attempts;
        publish(i);
        holdReset(i);
        pause(20);
        pinMode(XSHUT_PINS[i], INPUT);
        pause(50);
        // A fresh object forgets the old software address after hardware reset.
        sensors_[i] = VL53L0X();
        sensors_[i].setBus(&Wire);
        sensors_[i].setTimeout(150);
        uint8_t model = 0;
        if (!readBytes(0x29, 0xC0, &model, 1) || model != 0xEE || !sensors_[i].init()) {
            fault(i, State::InitFailed);
            return;
        }
        sensors_[i].setAddress(ADDRESSES[i]);
        if (sensors_[i].last_status != 0 ||
            !readBytes(ADDRESSES[i], 0xC0, &model, 1) || model != 0xEE ||
            !sensors_[i].setMeasurementTimingBudget(33000)) {
            fault(i, State::InitFailed);
            return;
        }
        sensors_[i].startContinuous();
        if (sensors_[i].last_status != 0) {
            fault(i, State::I2cError);
            return;
        }
        active_[i] = true;
        lastFrame_[i] = millis();
        local_[i].state = State::Measuring;
        publish(i);
        Serial0.printf("ToF %s ready: address=0x%02X XSHUT=%u\n", NAMES[i], ADDRESSES[i], XSHUT_PINS[i]);
    }
    void poll(uint8_t i) {
        uint8_t ready = 0;
        if (!readBytes(ADDRESSES[i], 0x13, &ready, 1)) {
            fault(i, State::I2cError);
            return;
        }
        if ((ready & 7) == 0) {
            if (millis() - lastFrame_[i] >= FRAME_TIMEOUT_MS) fault(i, State::Timeout);
            return;
        }
        uint8_t result[12];
        if (!readBytes(ADDRESSES[i], 0x14, result, sizeof(result)) ||
            !writeByte(ADDRESSES[i], 0x0B, 1)) {
            fault(i, State::I2cError);
            return;
        }
        Reading& value = local_[i];
        value.rawMm = static_cast<uint16_t>((static_cast<uint16_t>(result[10]) << 8) | result[11]);
        value.deviceStatus = (result[0] & 0x78) >> 3;
        // ST internal code 11 = RANGECOMPLETE. This is a conservative device
        // status check, not the full ST PAL sigma/signal quality evaluation.
        value.valid = value.deviceStatus == 11 && value.rawMm > 0 && value.rawMm < 8190;
        value.hasFrame = true;
        value.frameAt = lastFrame_[i] = millis();
        value.state = value.valid ? State::Ok : State::NoRange;
        publish(i);  // Invalid frames remain live; they do not cause reset loops.
    }
    void printReadings() {
        Reading values[COUNT];
        snapshot(values);
        for (uint8_t i = 0; i < COUNT; ++i) {
            if (values[i].valid) {
                const float corrected = correctedMillimeters(i, values[i].rawMm);
                Serial0.printf("%s raw=%u corrected=%.1f mm ", NAMES[i], values[i].rawMm, corrected);
                if (i == 0) Serial0.printf("bumper_clearance=%.1f mm ", frontClearanceMillimeters(corrected));
            }
            else Serial0.printf("%s=%s(raw=%u,device=%d) ", NAMES[i], stateName(values[i].state),
                                values[i].rawMm, values[i].deviceStatus);
        }
        Serial0.println();
    }
};
}  // namespace RoverTof
