#pragma once

#include "imu_base.h"

class BMI160 final : public ImuI2CBase
{
public:
    using ImuI2CBase::ImuI2CBase;

    // GYR_RANGE 0x02 (+/-500 deg/s) gives 4 times the +/-2000 deg/s sensitivity: 16.4 * 4 = 65.6 LSB/(deg/s).
    static constexpr ImuProperties rangeProperties() { return {9.80665f / 16384.0f, 1.0f / 65.6f, false}; }

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;
};

class BMI270 final : public ImuI2CBase
{
public:
    using ImuI2CBase::ImuI2CBase;

    // +/-2 g and +/-500 deg/s across the signed 16-bit range.
    static constexpr ImuProperties rangeProperties() { return {9.80665f / 16384.0f, 500.0f / 32768.0f, false}; }
    static bool decodeSample(const uint8_t *data, size_t size, uint8_t gyroCas, imu_raw_data_t &sample);

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    bool uploadConfiguration() const;
    uint8_t gyroCas = 0;
};

// Both BMI323 and BMI330 use the same word-addressed motion registers.
class BMI3xx final : public ImuI2CBase
{
public:
    BMI3xx(uint8_t address, ImuSensor sensor) : ImuI2CBase(address), m_sensor(sensor) {}

    // +/-2 g and +/-500 deg/s across the signed 16-bit range.
    static constexpr ImuProperties rangeProperties() { return {9.80665f / 16384.0f, 500.0f / 32768.0f, false}; }
    static bool decodeSample(ImuSensor sensor, const uint8_t *data, size_t size, imu_raw_data_t &sample);

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    bool writeWord(uint8_t reg, uint16_t value) const;
    bool readWord(uint8_t reg, uint16_t &value) const;

    const ImuSensor m_sensor;
    uint8_t ready = 0;
};

class BNO055 final : public ImuI2CBase
{
public:
    using ImuI2CBase::ImuI2CBase;

    // IMU mode, 100 LSB per m/s^2 and 16 LSB per deg/s.
    static constexpr ImuProperties rangeProperties() { return {0.01f, 1.0f / 16.0f, true}; }
    static bool decodeSample(const uint8_t *data, size_t size, imu_raw_data_t &sample);

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    uint32_t lastReadUs = 0;
};

// SH-2 may pack multiple reports together or send each in its own packet.
class BNO08xReports
{
public:
    bool append(const uint8_t *data, size_t size, ImuSensor sensor, uint32_t nowUs, imu_raw_data_t &sample);

private:
    imu_raw_data_t pending = {};
    uint8_t ready = 0;
};

class BNO08x final : public ImuI2CBase
{
public:
    BNO08x(uint8_t address, ImuSensor sensor) : ImuI2CBase(address), m_sensor(sensor) {}

    // SH-2 acceleration is Q8 m/s^2 and calibrated angular velocity is Q9 rad/s.
    static constexpr ImuProperties rangeProperties() { return {1.0f / 256.0f, 57.29577951f / 512.0f, true}; }
    static ImuSensor identify(uint8_t address);
    static ImuSensor sensorFromProductId(const uint8_t *data, size_t size);

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    const ImuSensor m_sensor;
    BNO08xReports reports;
    uint32_t nextPollUs = 0;
    uint8_t controlSequence = 1; // Product ID request used sequence zero.
    uint8_t commandSequence = 0;
};
