#pragma once

#include "imu_types.h"

// Convert yaw to equivalent steering once per IMU sample.
struct ImuCorrection
{
    float measuredSteering;
    float maxIntendedSteering; // Gyro rate limit converted to stick counts.
    int16_t gain;
    uint16_t start;
    uint16_t maximum;

    static ImuCorrection prepare(const imu_mixer_t &mixer, float yawRateDps);
    int32_t calculate(int32_t throttle, int32_t steering) const;
};

uint8_t imumixer_configured_mode();
uint8_t imumixer_active_mode();
int32_t imumixer_getCorrection(int32_t throttle, int32_t steering);
void imumixer_premix();
void imumixer_postmix();
