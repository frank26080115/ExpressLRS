#pragma once

#include <stdint.h>
#include <stdbool.h>

enum
{
    IMUMIXMODE_OFF,   // Disable channel correction. Attitude and calibration remain active.
    IMUMIXMODE_PRE,   // acts on a steering channel input, before mixing
    IMUMIXMODE_POST,  // acts on the left and right channel output, after mixing
};

// Stored values match the order of the mounting selector in the web panel.
enum imu_orientation_t : uint8_t
{
    IMU_CUSTOM = 0,
    IMU_Z_UP,
    IMU_Z_DOWN,
    IMU_X_UP,
    IMU_X_DOWN,
    IMU_Y_UP,
    IMU_Y_DOWN,
};

typedef struct __attribute__((packed))
{
    uint8_t imu_mix_mode; // one of IMUMIXMODE_*
    uint8_t ch_left;  // 0 means unused or obtain from custom mixer, otherwise, this is left channel
    uint8_t ch_right; // 0 means unused or obtain from custom mixer, otherwise, this is the right channel
    // Fraction of the steering error to add, in tenths of a percent.
    // 1000 = 100%, 500 = 50%, 0 = off. Negative values reverse correction.
    // At full movement intention, a 5% stick error adds 5% at 1000 or 2.5% at 500.
    int16_t correction_gain;
    // Measured turn rate in deg/s at 10% steering. Scale linearly with signed steering
    // input to get the intended yaw rate (e.g. twice this rate at 20% steering).
    // This also converts measured yaw back to equivalent steering. Zero disables correction.
    float steering_intention_rate;
    uint16_t movement_intention_start; // “Movement Intention” means how far away from center the throttle or steering is, sum the absolutes of these up. The “Movement Intention Start Point” is a deadzone for this. Between “Movement Intention Start Point” and “Movement Intention Max Point”, the correction gain is ramped from 0 to the actual correction gain set.
    uint16_t movement_intention_max;
    float calibration_quaternion[4]; // Custom sensor-to-robot rotation [w, x, y, z]. Presets leave it intact.
    uint8_t ch_switch; // 0 means unassigned, otherwise, this enables or disables the IMU functionality
    uint8_t ch_calibration; // Runtime gyro drift calibration switch, 0 disables it. Never changes the mounting rotation.
    imu_orientation_t preset_orientation; // 0 uses calibration_quaternion.
} imu_mixer_t;
