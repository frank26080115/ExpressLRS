// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_NATIVE) || (defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32))

#include "imu_invensense.h"
#include "imu_utils.h"

#if !defined(TARGET_NATIVE)
#include <Arduino.h>
#endif

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

namespace
{
#if !defined(TARGET_NATIVE)
namespace mpu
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
}

namespace icm20948
{
constexpr uint8_t REG_BANK_SEL = 0x7F;
// User bank 0
constexpr uint8_t PWR_MGMT_1 = 0x06;
constexpr uint8_t PWR_MGMT_2 = 0x07;
constexpr uint8_t INT_ENABLE_1 = 0x11;
constexpr uint8_t INT_STATUS_1 = 0x1A;
constexpr uint8_t DATA_READY = 0x01;
constexpr uint8_t ACCEL_XOUT_H = 0x2D;
// User bank 2
constexpr uint8_t GYRO_SMPLRT_DIV = 0x00;
constexpr uint8_t GYRO_CONFIG_1 = 0x01;
constexpr uint8_t ODR_ALIGN_EN = 0x09;
constexpr uint8_t ACCEL_SMPLRT_DIV_1 = 0x10;
constexpr uint8_t ACCEL_SMPLRT_DIV_2 = 0x11;
constexpr uint8_t ACCEL_CONFIG = 0x14;
}

namespace icm426xx
{
constexpr uint8_t DEVICE_CONFIG = 0x11;
constexpr uint8_t ACCEL_DATA_X1 = 0x1F;
constexpr uint8_t INT_STATUS = 0x2D;
constexpr uint8_t DATA_READY = 0x08;
constexpr uint8_t PWR_MGMT0 = 0x4E;
constexpr uint8_t GYRO_CONFIG0 = 0x4F;
constexpr uint8_t ACCEL_CONFIG0 = 0x50;
constexpr uint8_t GYRO_ACCEL_CONFIG0 = 0x52;
}
#endif
}

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

#if !defined(TARGET_NATIVE)
bool MPU6xxx::initialize()
{
    using namespace mpu;
    if (!writeRegister(PWR_MGMT_1, 0x01) || // Wake with PLL clock selection.
        !writeRegister(CONFIG, 0x03) ||     // Gyro low-pass filter, 1 kHz base rate.
        !writeRegister(SMPLRT_DIV, 3) ||    // 1000 / (3 + 1) = 250 Hz.
        !writeRegister(GYRO_CONFIG, 0x08) || // +/-500 deg/s
        !writeRegister(ACCEL_CONFIG, 0))    // +/-2 g
        return false;

    // Only the MPU6050 uses CONFIG for both filters.
    if (m_sensor != ImuSensor::MPU6050 && !writeRegister(ACCEL_CONFIG2, 0x03))
        return false;

    return writeRegister(INT_ENABLE, DATA_READY);
}

ImuBase::PollResult MPU6xxx::poll(imu_raw_data_t &sample)
{
    // One burst clears status and captures accel, temperature and gyro.
    uint8_t data[15];
    if (!readRegister(mpu::INT_STATUS, data, sizeof(data)))
        return PollResult::Error;
    if (!(data[0] & mpu::DATA_READY))
        return PollResult::Waiting;

    if (!decodeSample(m_sensor, data + 1, sizeof(data) - 1, sample))
        return PollResult::Waiting;
    sample.timestamp = micros();
    return PollResult::Sample;
}

bool ICM20948::initialize()
{
    using namespace icm20948;
    // Six-axis operation only. Leave the auxiliary magnetometer disabled.
    if (!writeRegister(REG_BANK_SEL, 0) || !writeRegister(PWR_MGMT_1, 0x01) ||
        !writeRegister(PWR_MGMT_2, 0))
        return false;

    vTaskDelay(pdMS_TO_TICKS(40) + 1);
    // Align both sensors at 1125 / (4 + 1) = 225 Hz, with DLPF setting 3.
    const bool configured = writeRegister(REG_BANK_SEL, 0x20) &&
                            writeRegister(GYRO_CONFIG_1, 0x1B) &&
                            writeRegister(ACCEL_CONFIG, 0x19) &&
                            writeRegister(ODR_ALIGN_EN, 1) &&
                            writeRegister(GYRO_SMPLRT_DIV, 4) &&
                            writeRegister(ACCEL_SMPLRT_DIV_1, 0) &&
                            writeRegister(ACCEL_SMPLRT_DIV_2, 4);
    // Return to bank 0 even if configuration failed.
    return writeRegister(REG_BANK_SEL, 0) && configured && writeRegister(INT_ENABLE_1, DATA_READY);
}

ImuBase::PollResult ICM20948::poll(imu_raw_data_t &sample)
{
    using namespace icm20948;
    return pollMotion(ImuSensor::ICM20948, INT_STATUS_1, DATA_READY, ACCEL_XOUT_H, sample);
}

bool ICM426xx::initialize()
{
    using namespace icm426xx;
    // Restore big-endian data and the invalid-sample marker before enabling motion.
    if (!writeRegister(DEVICE_CONFIG, 0x01))
        return false;
    vTaskDelay(pdMS_TO_TICKS(1) + 1);

    if (!writeRegister(GYRO_CONFIG0, 0x47) ||       // +/-500 deg/s, 200 Hz
        !writeRegister(ACCEL_CONFIG0, 0x67) ||      // +/-2 g, 200 Hz
        !writeRegister(GYRO_ACCEL_CONFIG0, 0x44) || // 40 Hz low-pass filters
        !writeRegister(PWR_MGMT0, 0x0F))            // Both sensors in low-noise mode
        return false;

    // No writes for 200 us after enabling. Keep the gyro on for at least 45 ms.
    vTaskDelay(pdMS_TO_TICKS(45) + 1);
    return true;
}

ImuBase::PollResult ICM426xx::poll(imu_raw_data_t &sample)
{
    using namespace icm426xx;
    return pollMotion(ImuSensor::ICM42688P, INT_STATUS, DATA_READY, ACCEL_DATA_X1, sample);
}

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

ImuBase::PollResult InvenSense::pollMotion(ImuSensor sensor, uint8_t statusReg, uint8_t readyMask,
                                          uint8_t dataReg, imu_raw_data_t &sample) const
{
    uint8_t status;
    if (!readRegister(statusReg, &status, 1))
        return PollResult::Error;
    if (!(status & readyMask))
        return PollResult::Waiting;

    uint8_t data[12];
    if (!readRegister(dataReg, data, sizeof(data)))
        return PollResult::Error;
    if (!decodeSample(sensor, data, sizeof(data), sample))
        return PollResult::Waiting;
    sample.timestamp = micros();
    return PollResult::Sample;
}
#endif

bool InvenSense::decodeSample(ImuSensor sensor, const uint8_t *data, size_t size, imu_raw_data_t &sample)
{
    // Legacy parts put two temperature bytes between the accelerometer and gyro.
    const size_t gyroOffset = (sensor == ImuSensor::ICM20948 || sensor == ImuSensor::ICM42688P) ? 6 : 8;
    if (size != gyroOffset + 6)
        return false;

    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.accel[axis] = imu_readI16BE(data + 2 * axis);
        sample.gyro[axis] = imu_readI16BE(data + gyroOffset + 2 * axis);
        // DS-000347: with default invalid-data handling, -32768 is not a measurement.
        if (sensor == ImuSensor::ICM42688P && (sample.accel[axis] == INT16_MIN || sample.gyro[axis] == INT16_MIN))
            return false;
    }
    sample.sensor = sensor;
    sample.hasGyroBias = false;
    return true;
}

#endif
