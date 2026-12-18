// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "imu_mpu6xxx.h"
#include <Arduino.h>

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

namespace
{
constexpr uint8_t SMPLRT_DIV = 0x19;
constexpr uint8_t CONFIG = 0x1A;
constexpr uint8_t GYRO_CONFIG = 0x1B;
constexpr uint8_t ACCEL_CONFIG = 0x1C;
constexpr uint8_t ACCEL_CONFIG2 = 0x1D;
constexpr uint8_t INT_ENABLE = 0x38;
constexpr uint8_t INT_STATUS = 0x3A;
constexpr uint8_t PWR_MGMT_1 = 0x6B;
constexpr uint8_t DATA_READY = 0x01;

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------

int16_t readAxisBE(const uint8_t *bytes);
}

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

bool MPU6xxx::initialize()
{
    if (!writeRegister(PWR_MGMT_1, 0x01) || // Wake with PLL clock selection.
        !writeRegister(CONFIG, 0x03) ||     // Gyro low-pass filter, 1 kHz base rate.
        !writeRegister(SMPLRT_DIV, 3) ||    // 1000 / (3 + 1) = 250 Hz.
        !writeRegister(GYRO_CONFIG, 0) ||   // +/-250 deg/s
        !writeRegister(ACCEL_CONFIG, 0))    // +/-2 g
        return false;

    // CONFIG filters both sensors on the MPU6050. The MPU6500 has a
    // separate accelerometer filter, set to 41 Hz to match its gyro.
    if (m_sensor == ImuSensor::MPU6500 && !writeRegister(ACCEL_CONFIG2, 0x03))
        return false;

    return writeRegister(INT_ENABLE, DATA_READY);
}

ImuBase::PollResult MPU6xxx::poll(imu_raw_data_t &sample)
{
    // One burst reads and clears status, then captures accel, temperature and gyro.
    uint8_t data[15];
    if (!readRegister(INT_STATUS, data, sizeof(data)))
    {
        return PollResult::Error;
    }

    if (!(data[0] & DATA_READY))
    {
        return PollResult::Waiting;
    }

    sample.timestamp = micros();
    sample.sensor = m_sensor;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.accel[axis] = readAxisBE(&data[1 + axis * 2]);
        sample.gyro[axis] = readAxisBE(&data[9 + axis * 2]);
    }
    return PollResult::Sample;
}

// -----------------------------------------------------------------------------
// Small Helpers
// -----------------------------------------------------------------------------

namespace
{
int16_t readAxisBE(const uint8_t *bytes)
{
    return static_cast<int16_t>((bytes[0] << 8) | bytes[1]);
}
}

#endif
