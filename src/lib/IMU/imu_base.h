#pragma once

#include <stdint.h>
#include <stddef.h>
#include <memory>

// Scalar first. Drivers report sensor-to-world orientation before mounting.
struct ImuQuaternion
{
    float w, x, y, z;
    ImuQuaternion normalized() const;
};

// Identify the part independently of the driver class shared by related models.
// 7-bit I2C addresses followed by the register or protocol used for identification.
// Each signature distinguishes the listed candidates at that address. Other
// parts can share an ID, so a match alone does not guarantee the exact model.
enum class ImuSensor : uint8_t
{
    Undetected = 0,
    MPU6050,        // 0x68 or 0x69    WHO_AM_I 0x75 = 0x68 (also MPU6000)
    BMI160,         // 0x68 or 0x69    CHIP_ID  0x00 = 0xD1
    LSM6DSV16X,     // 0x6A or 0x6B    WHO_AM_I 0x0F = 0x70 (also LSM6DSV and LSM6DSV32X)
    MPU6500,        // 0x68 or 0x69    WHO_AM_I 0x75 = 0x70
    ICM20948,       // 0x68 or 0x69    WHO_AM_I 0x00 = 0xEA (bank 0)
    ICM20689,       // 0x68 or 0x69    WHO_AM_I 0x75 = 0x98
    ICM42688P,      // 0x68 or 0x69    WHO_AM_I 0x75 = 0x47 (bank 0)
    LSM6DSO,        // 0x6A or 0x6B    WHO_AM_I 0x0F = 0x6C (also LSM6DSOX)
    LSM9DS1,        // 0x6A or 0x6B    WHO_AM_I 0x0F = 0x68 (accel/gyro, also LSM6DS0)
                    // 0x1C or 0x1E    WHO_AM_I 0x0F = 0x3D (magnetometer)
    BNO055,         // 0x28 or 0x29    CHIP_ID  0x00 = 0xA0 (page 0)
    BMI330,         // 0x68 or 0x69    CHIP_ID  0x00 = 0x48 (after two I2C dummy bytes)
    BMI323,         // 0x68 or 0x69    CHIP_ID  0x00 = 0x43 (after two I2C dummy bytes)
    ISM330DHCX,     // 0x6A or 0x6B    WHO_AM_I 0x0F = 0x6B (also LSM6DSRX)
    BNO085,         // 0x4A or 0x4B    SH-2 Product ID, application firmware part 10004148
    BNO086,         // 0x4A or 0x4B    SH-2 Product ID, application firmware part 10004563
    BMI270,         // 0x68 or 0x69    CHIP_ID  0x00 = 0x24
};

struct ImuProperties
{
    float accel_mps2_per_lsb;
    float gyro_dps_per_lsb;
    bool hasInternalAHRS;
};

struct imu_raw_data_t
{
    ImuSensor sensor;
    bool hasGyroBias; // Hardware supplies the bias or has already removed it.
    uint32_t timestamp; // Local micros() at receipt. All timeouts use this clock.
    uint16_t sensorTime; // Optional wrapping sensor counter for Mahony integration only.
    uint16_t sensorTickUs; // Zero when the measurement has no sensor timestamp.
    int16_t accel[3];
    int16_t gyro[3];
    ImuQuaternion attitude;
    float gyro_bias_dps[3];

    bool hasSensor() const { return sensor != ImuSensor::Undetected; }

    float gyroDps(unsigned axis, const ImuProperties &properties) const
    {
        return gyro[axis] * properties.gyro_dps_per_lsb - (hasGyroBias ? gyro_bias_dps[axis] : 0.0f);
    }
};

class ImuBase
{
public:
    virtual ~ImuBase() = default;
    enum class PollResult { Waiting, Sample, Error };

    // Fixed for the driver's configured ranges, independent of the current sample.
    virtual ImuProperties properties() const { return {}; }

    // The undetected state produces no samples and sleeps between probes.
    virtual PollResult poll(imu_raw_data_t &) { return PollResult::Waiting; }
    virtual void sleep() const;
};

class UndetectedImu final : public ImuBase {};

class ImuI2CBase : public ImuBase
{
public:
    // Probe before constructing a driver. Only the IMU worker owns the result.
    static std::unique_ptr<ImuI2CBase> create();
    ImuI2CBase(uint8_t address, ImuSensor sensor) : m_sensor(sensor), m_address(address) {}
    ImuSensor sensor() const { return m_sensor; }

    ImuProperties properties() const override = 0;
    virtual bool initialize() = 0;
    PollResult poll(imu_raw_data_t &sample) override = 0;
    void sleep() const override;

protected:
    const ImuSensor m_sensor;
    uint8_t address() const { return m_address; }
    bool readRegister(uint8_t reg, uint8_t *data, size_t size) const;
    bool writeRegister(uint8_t reg, uint8_t value) const;
    bool writeRegister(uint8_t reg, const uint8_t *data, size_t size) const;

private:
    struct IdRegisters;
    static IdRegisters detect();
    static bool readRegister(uint8_t address, uint8_t reg, uint8_t *data, size_t size);

    const uint8_t m_address;
};
