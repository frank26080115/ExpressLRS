// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "imu_bmi160.h"
#include <Arduino.h>

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

namespace
{
constexpr uint8_t CHIP_ID = 0x00;
constexpr uint8_t PMU_STATUS = 0x03;
constexpr uint8_t GYR_X_LSB = 0x0C;
constexpr uint8_t REG_STATUS = 0x1B;
constexpr uint8_t ACC_CONF = 0x40;
constexpr uint8_t ACC_RANGE = 0x41;
constexpr uint8_t GYR_CONF = 0x42;
constexpr uint8_t GYR_RANGE = 0x43;
constexpr uint8_t CMD = 0x7E;
constexpr uint8_t ACC_NORMAL = 0x11;
constexpr uint8_t GYR_NORMAL = 0x15;
constexpr uint8_t BOTH_READY = 0xC0;

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------

int16_t readAxisLE(const uint8_t *bytes);
}

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

bool BMI160::initialize()
{
    if (!detect(CHIP_ID, 0xD1) || !writeRegister(CMD, ACC_NORMAL))
    {
        return false;
    }

    // Allow each power-mode command to finish before issuing the next write.
    // The extra tick accounts for starting a delay just before a tick boundary.
    vTaskDelay(pdMS_TO_TICKS(4) + 1);
    if (!writeRegister(CMD, GYR_NORMAL))
    {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(80) + 1);

    uint8_t power;
    return readRegister(PMU_STATUS, &power, 1) && (power & 0x3C) == 0x14 &&
           writeRegister(ACC_CONF, 0x29) && // 200 Hz, normal bandwidth
           writeRegister(ACC_RANGE, 0x03) && // +/-2 g
           writeRegister(GYR_CONF, 0x29) && // 200 Hz, normal bandwidth
           writeRegister(GYR_RANGE, 0x03);   // +/-250 degrees/s
}

ImuBase::PollResult BMI160::poll(imu_raw_data_t &sample)
{
    uint8_t status;
    if (!readRegister(REG_STATUS, &status, 1))
    {
        return PollResult::Error;
    }
    if ((status & BOTH_READY) != BOTH_READY)
    {
        return PollResult::Waiting;
    }

    // Reading the six little-endian axes in one burst clears both ready bits.
    uint8_t data[12];
    if (!readRegister(GYR_X_LSB, data, sizeof(data)))
    {
        return PollResult::Error;
    }

    sample.timestamp = micros();
    sample.sensor = "BMI160";
    sample.accel_mps2_per_lsb = 9.80665f / 16384.0f;
    sample.gyro_dps_per_lsb = 1.0f / 131.2f;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.gyro[axis] = readAxisLE(&data[axis * 2]);
        sample.accel[axis] = readAxisLE(&data[6 + axis * 2]);
    }
    return PollResult::Sample;
}

// -----------------------------------------------------------------------------
// Small Helpers
// -----------------------------------------------------------------------------

namespace
{
int16_t readAxisLE(const uint8_t *bytes)
{
    return static_cast<int16_t>(bytes[0] | (bytes[1] << 8));
}
}

#endif
