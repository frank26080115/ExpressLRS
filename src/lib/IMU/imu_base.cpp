// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "imu_base.h"
#include "imu_bosch.h"
#include "imu_invensense.h"
#include "imu_lsmxxx.h"
#include <new>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// -----------------------------------------------------------------------------
// Types
// -----------------------------------------------------------------------------

struct ImuI2CBase::IdRegisters
{
    struct Pair
    {
        uint8_t address[2];
        uint8_t data[2][4];

        // Zero is reserved for a failed read or no match.
        uint8_t addressFor(uint8_t expected, size_t offset = 0) const
        {
            for (unsigned i = 0; i < 2; ++i)
                if (address[i] && data[i][offset] == expected)
                    return address[i];
            return 0;
        }
    };

    Pair stWhoAmI;
    Pair bmiOrIcmChipId;
    Pair mpuOrIcmWhoAmI;
    Pair bnoChipId;
    Pair magnetometerWhoAmI;
};

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

std::unique_ptr<ImuI2CBase> ImuI2CBase::create()
{
    // Prefer the on-chip fusion engine when multiple IMUs are present.
    IdRegisters ids = detect();
    using Driver = std::unique_ptr<ImuI2CBase>;
    if (const uint8_t address = ids.stWhoAmI.addressFor(0x70))
        return Driver(new (std::nothrow) LSM6DSV16X(address));
    if (const uint8_t address = ids.bnoChipId.addressFor(0xA0))
        return Driver(new (std::nothrow) BNO055(address));
    // BNO08x uses SHTP packets for identification and has no ID register.
    for (uint8_t address = 0x4A; address <= 0x4B; ++address)
    {
        const ImuSensor sensor = BNO08x::identify(address);
        if (sensor != ImuSensor::Undetected)
            return Driver(new (std::nothrow) BNO08x(address, sensor));
    }

    // On MPU6500 and ICM20689, register 0x00 is factory gyro self-test
    // data. Ignore it as a chip ID only at the address that matched 0x75.
    for (unsigned i = 0; i < 2; ++i)
    {
        const auto &who = ids.mpuOrIcmWhoAmI;
        if (who.address[i] && (who.data[i][0] == 0x70 || who.data[i][0] == 0x98))
            ids.bmiOrIcmChipId.address[i] = 0;
    }

    if (const uint8_t address = ids.bmiOrIcmChipId.addressFor(0xD1))
        return Driver(new (std::nothrow) BMI160(address));
    if (const uint8_t address = ids.bmiOrIcmChipId.addressFor(0x24))
        return Driver(new (std::nothrow) BMI270(address));
    if (const uint8_t address = ids.mpuOrIcmWhoAmI.addressFor(0x68))
        return Driver(new (std::nothrow) MPU6xxx(address, ImuSensor::MPU6050));
    if (const uint8_t address = ids.mpuOrIcmWhoAmI.addressFor(0x70))
        return Driver(new (std::nothrow) MPU6xxx(address, ImuSensor::MPU6500));
    if (const uint8_t address = ids.mpuOrIcmWhoAmI.addressFor(0x98))
        return Driver(new (std::nothrow) MPU6xxx(address, ImuSensor::ICM20689));
    if (const uint8_t address = ids.bmiOrIcmChipId.addressFor(0xEA))
        return Driver(new (std::nothrow) ICM20948(address));
    if (const uint8_t address = ids.mpuOrIcmWhoAmI.addressFor(0x47))
        return Driver(new (std::nothrow) ICM426xx(address));

    // On other devices at 0x68/0x69 the third byte can be unrelated data.
    // Check their primary IDs before interpreting it as a BMI3xx ID.
    if (const uint8_t address = ids.bmiOrIcmChipId.addressFor(0x43, 2))
        return Driver(new (std::nothrow) BMI3xx(address, ImuSensor::BMI323));
    if (const uint8_t address = ids.bmiOrIcmChipId.addressFor(0x48, 2))
        return Driver(new (std::nothrow) BMI3xx(address, ImuSensor::BMI330));

    if (const uint8_t address = ids.stWhoAmI.addressFor(0x6C))
        return Driver(new (std::nothrow) LSM6DSO(address, ImuSensor::LSM6DSO));
    // Assume ISM330DHCX for the ID shared with LSM6DSRX.
    if (const uint8_t address = ids.stWhoAmI.addressFor(0x6B))
        return Driver(new (std::nothrow) LSM6DSO(address, ImuSensor::ISM330DHCX));

    // The LSM6DS0 also reports 0x68. Check the LSM9DS1's second identity
    // before configuring the accel/gyro, even though fusion uses only six axes.
    const uint8_t lsm9Address = ids.stWhoAmI.addressFor(0x68);
    if (lsm9Address && ids.magnetometerWhoAmI.addressFor(0x3D))
        return Driver(new (std::nothrow) LSM9DS1(lsm9Address));

    return nullptr;
}

ImuI2CBase::IdRegisters ImuI2CBase::detect()
{
    // Finish all read-only probes before selecting or configuring a driver.
    const auto readPair = [](uint8_t low, uint8_t high, uint8_t reg, size_t size)
    {
        IdRegisters::Pair pair = {{low, high}, {}};
        for (unsigned i = 0; i < 2; ++i)
            if (!readRegister(pair.address[i], reg, pair.data[i], size))
                pair.address[i] = 0;
        return pair;
    };

    IdRegisters ids;
    ids.stWhoAmI = readPair(0x6A, 0x6B, 0x0F, 1);
    // BMI160, BMI270 and ICM20948 use byte zero. For BMI323/330 use addressFor(id, 2)
    // because two I2C dummy bytes precede the 16-bit CHIP_ID.
    ids.bmiOrIcmChipId = readPair(0x68, 0x69, 0x00, 4);
    ids.mpuOrIcmWhoAmI = readPair(0x68, 0x69, 0x75, 1);
    ids.bnoChipId = readPair(0x28, 0x29, 0x00, 1);
    ids.magnetometerWhoAmI = readPair(0x1C, 0x1E, 0x0F, 1);
    return ids;
}

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

bool ImuI2CBase::readRegister(uint8_t reg, uint8_t *data, size_t size) const
{
    return readRegister(m_address, reg, data, size);
}

bool ImuI2CBase::readRegister(uint8_t address, uint8_t reg, uint8_t *data, size_t size)
{
    Wire.beginTransmission(address);
    Wire.write(reg);
    // This combined write/read blocks the caller, so all IMU I2C transfers run on the dedicated IMU thread.
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size, true) != size)
    {
        return false;
    }
    return Wire.readBytes(data, size) == size;
}

bool ImuI2CBase::writeRegister(uint8_t reg, uint8_t value) const
{
    return writeRegister(reg, &value, 1);
}

bool ImuI2CBase::writeRegister(uint8_t reg, const uint8_t *data, size_t size) const
{
    Wire.beginTransmission(m_address);
    Wire.write(reg);
    Wire.write(data, size);
    // endTransmission blocks until the write completes or fails, so all IMU I2C work runs on the IMU thread.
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
