#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "imu_base.h"
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

void ImuBase::sleep() const
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}

void ImuI2CBase::sleep() const
{
    vTaskDelay(1);
}

bool ImuI2CBase::detect(uint8_t idRegister, uint8_t expectedId)
{
    constexpr uint8_t addresses[] = {0x68, 0x69};
    for (uint8_t address : addresses)
    {
        m_address = address;
        uint8_t id;
        if (readRegister(idRegister, &id, 1) && id == expectedId)
        {
            return true;
        }
    }
    return false;
}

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

#endif
