#pragma once
#include <stdint.h>
#include <stddef.h>

namespace RoverTof {
// Approximate calibration from the user's installed-sensor measurements.
// Each anchor uses the midpoint of the reported raw reading interval.
// Sensor order: FRONT, RIGHT_FRONT, RIGHT_MID. Values are millimeters.
struct CalibrationPoint { float raw; float actual; };
constexpr CalibrationPoint FRONT_CAL[] = {
    {50.0f, 50.0f}, {101.0f, 100.0f}, {223.0f, 200.0f}, {317.5f, 300.0f}
};
constexpr CalibrationPoint RIGHT_FRONT_CAL[] = {
    {67.5f, 30.0f}, {84.0f, 50.0f}, {150.5f, 120.0f}, {233.0f, 200.0f}
};
constexpr CalibrationPoint RIGHT_MID_CAL[] = {
    {48.5f, 30.0f}, {60.0f, 50.0f}, {129.0f, 120.0f}, {213.5f, 200.0f}
};
constexpr size_t CAL_POINTS = 4;

// Geometric installation offset, separate from sensor bias correction.
// Forward-facing sensor relocated to the frontmost right corner (2026-12-04).
// User reports zero longitudinal setback from the leading edge.
// Clearance applies along this sensor's sightline, not across the full nose.
// It does not establish coverage of other bumper corners or angled obstacles.
constexpr float FRONT_SENSOR_TO_NOSE_MM = 0.0f;
constexpr float FRONT_WARNING_CLEARANCE_MM = 20.0f;

inline const CalibrationPoint* calibrationFor(uint8_t index) {
    return index == 0 ? FRONT_CAL : index == 1 ? RIGHT_FRONT_CAL : RIGHT_MID_CAL;
}

inline float correctedMillimeters(uint8_t index, uint16_t raw) {
    const CalibrationPoint* points = calibrationFor(index);
    const float value = static_cast<float>(raw);
    float corrected;
    if (value <= points[0].raw) {
        // Outside the measured span, keep the endpoint offset rather than
        // extending a slope indefinitely. Accuracy there is not calibrated.
        corrected = value + points[0].actual - points[0].raw;
    } else if (value >= points[CAL_POINTS - 1].raw) {
        corrected = value + points[CAL_POINTS - 1].actual - points[CAL_POINTS - 1].raw;
    } else {
        corrected = value;
        for (size_t i = 1; i < CAL_POINTS; ++i) if (value <= points[i].raw) {
            const float fraction = (value - points[i - 1].raw) / (points[i].raw - points[i - 1].raw);
            corrected = points[i - 1].actual + fraction * (points[i].actual - points[i - 1].actual);
            break;
        }
    }
    return corrected < 0.0f ? 0.0f : corrected;
}

inline bool inCalibratedSpan(uint8_t index, uint16_t raw) {
    const CalibrationPoint* points = calibrationFor(index);
    return raw >= points[0].raw && raw <= points[CAL_POINTS - 1].raw;
}

// Keep signed clearance: negative values mean at/beyond the approximate limit.
// Never turn an invalid measurement into a valid clearance by clamping it.
inline float frontClearanceMillimeters(float corrected) {
    return corrected - FRONT_SENSOR_TO_NOSE_MM;
}
}  // namespace RoverTof
