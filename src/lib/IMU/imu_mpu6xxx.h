#pragma once

#include "imu_base.h"

class MPU6xxx final : public ImuI2CBase
{
public:
    MPU6xxx(uint8_t address, ImuSensor sensor) : ImuI2CBase(address), m_sensor(sensor) {}

    // MPU6050 and MPU6500 share the same scales at +/-2 g and +/-250 deg/s.
    static constexpr ImuProperties rangeProperties() { return {9.80665f / 16384.0f, 1.0f / 131.0f, false}; }

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    const ImuSensor m_sensor;
};
