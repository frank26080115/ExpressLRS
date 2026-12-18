#pragma once

#include "imu_base.h"

class InvenSense : public ImuI2CBase
{
public:
    using ImuI2CBase::ImuI2CBase;

    // All five parts use +/-2 g and +/-500 deg/s with software fusion.
    static constexpr ImuProperties rangeProperties() { return {9.80665f / 16384.0f, 1.0f / 65.5f, false}; }
    ImuProperties properties() const override { return rangeProperties(); }

    // Start at the first accelerometer byte. The caller supplies the acquisition timestamp.
    static bool decodeSample(ImuSensor sensor, const uint8_t *data, size_t size, imu_raw_data_t &sample);

protected:
    PollResult pollMotion(ImuSensor sensor, uint8_t statusReg, uint8_t readyMask,
                          uint8_t dataReg, imu_raw_data_t &sample) const;
};

// MPU6050, MPU6500 and ICM20689 share the legacy motion register layout.
class MPU6xxx final : public InvenSense
{
public:
    MPU6xxx(uint8_t address, ImuSensor sensor) : InvenSense(address), m_sensor(sensor) {}

    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    const ImuSensor m_sensor;
};

class ICM20948 final : public InvenSense
{
public:
    using InvenSense::InvenSense;
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;
};

class ICM426xx final : public InvenSense
{
public:
    using InvenSense::InvenSense;
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;
};
