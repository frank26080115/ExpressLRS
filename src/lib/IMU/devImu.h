#pragma once

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)
#include "device.h"
#include "imu_types.h"
#include "imu_utils.h"

extern device_t IMU_device;

struct ImuStatus
{
    bool error;
    ImuSensor detectedSensor; // Remains known before the first sample and during outages.
    ImuReading reading;
    uint32_t calibrationId;
    enum class Calibration { Idle, Zeroing, Sampling, Ready, Motion } calibration;
    ImuQuaternion mounting;
    const char *calibrationFailure;
    float failedGravity;

    bool calibrating() const { return calibration == Calibration::Zeroing || calibration == Calibration::Sampling; }
    Calibration firstStage() const { return reading.raw.hasGyroBias ? Calibration::Sampling : Calibration::Zeroing; }
};

struct ImuCorrection;
bool imu_getCorrectionTerms(ImuCorrection &terms);

// Copies a consistent snapshot for the web task. A calibration request can
// fail if the sensor is offline or a capture is already running.
bool imu_getStatus(ImuStatus &status, bool startCalibration = false);
void imu_applySettings(const imu_mixer_t &mixer);
void imu_sendTelemetry(uint32_t nowMs);

#endif
