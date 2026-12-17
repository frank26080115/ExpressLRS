#pragma once

#include "imu_base.h"
#include "imu_types.h"
#include "crsf_protocol.h"

// All rotations are scalar first. The mounting rotation maps sensor axes to robot axes.
struct ImuQuaternion
{
    float w, x, y, z;
    ImuQuaternion normalized() const;
};

ImuQuaternion imu_mounting(const imu_mixer_t &mixer);

struct ImuReading
{
    imu_raw_data_t raw;
    float accel_mps2[3];
    float gyro_dps[3]; // After runtime bias subtraction
    ImuQuaternion quaternion; // Sensor to world
    float yaw_deg;            // Robot to world, relative heading
    float yaw_rate_dps;       // Angular velocity about the robot's up axis
};

void imu_update_attitude(ImuReading &reading, const ImuQuaternion &mount, uint32_t elapsedUs);
crsf_sensor_attitude_t imu_crsf_attitude(const ImuReading &reading, const ImuQuaternion &mount, bool error);

class ImuStillSamples
{
public:
    enum class Result { Sampling, Ready, Motion };
    Result add(const ImuReading &reading);
    ImuQuaternion mounting() const;
    void gyroBias(float bias[3]) const;

private:
    uint32_t startUs = 0;
    unsigned count = 0;
    float accelSum[3] = {};
    float gyroSum[3] = {};
};
