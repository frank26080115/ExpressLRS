#pragma once

#include <stdint.h>
#include <stdbool.h>

enum
{
    IMUMIXMODE_OFF,   // Disable channel correction. Attitude and calibration remain active.
    IMUMIXMODE_PRE,   // acts on a steering channel input, before mixing
    IMUMIXMODE_POST,  // acts on the left and right channel output, after mixing
};

typedef struct __attribute__((packed))
{
    uint8_t imu_mix_mode; // one of IMUMIXMODE_*
    uint8_t ch_left;  // 0 means unused or obtain from custom mixer, otherwise, this is left channel
    uint8_t ch_right; // 0 means unused or obtain from custom mixer, otherwise, this is the right channel
    // Steering offset per deg/s of error between the intended and measured yaw rates.
    // Post-mix applies the equivalent correction to the drive outputs.
    float correction_gain;
    // Measured turn rate in deg/s at 10% steering. Scale linearly with signed steering
    // input to get the intended yaw rate (e.g. twice this rate at 20% steering).
    // No correction is needed when the gyro measures the intended rate.
    float steering_intention_rate;
    uint16_t movement_intention_start; // “Movement Intention” means how far away from center the throttle or steering is, sum the absolutes of these up. The “Movement Intention Start Point” is a deadzone for this. Between “Movement Intention Start Point” and “Movement Intention Max Point”, the correction gain is ramped from 0 to the actual correction gain set.
    uint16_t movement_intention_max;
    float calibration_quaternion[4]; // Sensor to robot mounting rotation [w, x, y, z], calibrated in the web UI.
    uint8_t ch_switch; // 0 means unassigned, otherwise, this enables or disables the IMU functionality
    uint8_t ch_calibration; // Runtime gyro drift calibration switch, 0 disables it. Never changes the mounting rotation.
} imu_mixer_t;
