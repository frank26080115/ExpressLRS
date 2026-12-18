// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "imu_base.h"
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

bool ImuI2CBase::detect(uint8_t idRegister, uint8_t expectedId, uint8_t addressLow)
{
    // The address select pin supplies bit zero of the 7-bit address.
    for (uint8_t pin = 0; pin < 2; ++pin)
    {
        m_address = addressLow | pin;
        uint8_t id;
        if (readRegister(idRegister, &id, 1) && id == expectedId)
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

bool ImuI2CBase::readRegister(uint8_t reg, uint8_t *data, size_t size) const
{
    Wire.beginTransmission(m_address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(m_address, size, true) != size)
    {
        return false;
    }
    return Wire.readBytes(data, size) == size;
}

bool ImuI2CBase::writeRegister(uint8_t reg, uint8_t value) const
{
    Wire.beginTransmission(m_address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

// -----------------------------------------------------------------------------
// Small Helpers
// -----------------------------------------------------------------------------

void ImuBase::sleep() const
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}

void ImuI2CBase::sleep() const
{
    vTaskDelay(1);
}

#endif
