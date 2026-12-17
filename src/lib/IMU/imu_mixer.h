#pragma once

#include "imu_types.h"

// Prepare the floating-point terms once per IMU sample.
struct ImuCorrection
{
    int32_t intendedAt10;
    int32_t measured;
    uint16_t start;
    uint16_t maximum;

    static ImuCorrection prepare(const imu_mixer_t &mixer, float yawRateDps);
    int32_t calculate(int32_t throttle, int32_t steering) const;
};

uint8_t imumixer_active_mode();
int32_t imumixer_getCorrection(int32_t throttle, int32_t steering);
void imumixer_premix();
void imumixer_postmix();
