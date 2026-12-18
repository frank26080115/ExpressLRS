#pragma once

#include "imu_base.h"

class MPU6050 final : public ImuI2CBase
{
public:
    using ImuI2CBase::ImuI2CBase;

    // +/-2 g, +/-250 deg/s
    static constexpr ImuProperties rangeProperties() { return {9.80665f / 16384.0f, 1.0f / 131.0f, false}; }

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;
};
