#pragma once

#include "imu_base.h"
#include "imu_types.h"
#include "crsf_protocol.h"

// Unaligned reads from sensor registers and packets.
uint32_t imu_readU32LE(const uint8_t *bytes);
uint32_t imu_readU24LE(const uint8_t *bytes);
uint16_t imu_readU16LE(const uint8_t *bytes);
int16_t imu_readI16LE(const uint8_t *bytes);
int16_t imu_readI16BE(const uint8_t *bytes);

// The mounting rotation maps sensor axes to robot axes.
ImuQuaternion imu_mounting(const imu_mixer_t &mixer);

struct ImuReading
{
    imu_raw_data_t raw;
    ImuProperties properties;
    float accel_mps2[3];
    float gyro_dps[3]; // After runtime bias subtraction
    ImuQuaternion quaternion; // Sensor to world
    float yaw_deg;            // Robot to world, relative heading
    float yaw_rate_dps;       // Angular velocity about the robot's up axis
};

// Local deadlines for independent steering, status and driver recovery decisions.
constexpr uint32_t IMU_SAMPLE_TIMEOUT_US = 100000;
constexpr uint32_t IMU_STATUS_TIMEOUT_US = 500000;
constexpr uint32_t IMU_RECOVERY_TIMEOUT_US = 5000000;

uint32_t imu_attitude_interval(const ImuReading &previous, const imu_raw_data_t &sample);
void imu_update_attitude(ImuReading &reading, const ImuQuaternion &mount, uint32_t elapsedUs);
crsf_sensor_attitude_t imu_crsf_attitude(const ImuReading &reading, const ImuQuaternion &mount, bool error);

class ImuStillSamples
{
public:
    enum class Result { Sampling, Ready, Motion };
    Result add(const ImuReading &reading, float gyroLimitDps = 5.0f, const float *zeroDps = nullptr);
    Result addFiltered(const ImuReading &reading, float gyroLimitDps, const float *zeroDps);
    const char *failure = nullptr;
    float gravity = -1; // Only populated on a failed gravity check.
    ImuQuaternion mounting() const;
    void gyroBias(float bias[3]) const;

private:
    Result check(const float accel[3], const float gyro[3], float gyroLimitDps, const float *zeroDps);
    uint32_t blockStart = 0;
    unsigned samples = 0, blockCount = 0;
    float blockAccel[3] = {}, blockGyro[3] = {};
    uint32_t startUs = 0;
    unsigned count = 0;
    float accelSum[3] = {};
    float gyroSum[3] = {};
};
