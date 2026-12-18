#pragma once

#include "imu_base.h"

// A FIFO read can end partway through a time slot. Only publish a slot once
// the gyro, accelerometer, game rotation and gyro bias have all arrived.
class LSM6DSV16XFifo
{
public:
    static constexpr size_t WORD_SIZE = 7;
    bool append(const uint8_t *word, imu_raw_data_t &sample);

private:
    imu_raw_data_t pending = {};
    uint8_t slot = 0;
    uint8_t received = 0;
};

class LSM6DSV16X final : public ImuI2CBase
{
public:
    explicit LSM6DSV16X(uint8_t address) : ImuI2CBase(address, ImuSensor::LSM6DSV16X) {}

    // +/-4 g, +/-500 deg/s, on-chip fusion
    static constexpr ImuProperties rangeProperties() { return {9.80665f * 0.000122f, 0.0175f, true}; }

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    LSM6DSV16XFifo fifo;
};

// LSM6DSO and ISM330DHCX use the same registers for this six-axis configuration.
// The ISM330DHCX machine learning core does not provide an attitude quaternion.
class LSM6DSO final : public ImuI2CBase
{
public:
    using ImuI2CBase::ImuI2CBase;

    // +/-4 g, +/-500 deg/s, software fusion
    static constexpr ImuProperties rangeProperties() { return {9.80665f * 0.000122f, 0.0175f, false}; }
    static void decodeSample(ImuSensor sensor, const uint8_t (&data)[12], imu_raw_data_t &sample);

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;
};

class LSM9DS1 final : public ImuI2CBase
{
public:
    explicit LSM9DS1(uint8_t address) : ImuI2CBase(address, ImuSensor::LSM9DS1) {}

    // +/-4 g, +/-500 deg/s, software fusion
    static constexpr ImuProperties rangeProperties() { return {9.80665f * 0.000122f, 0.0175f, false}; }

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    uint8_t startupSamples = 0;
};
