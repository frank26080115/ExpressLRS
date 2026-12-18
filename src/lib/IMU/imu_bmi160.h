#pragma once

#include "imu_base.h"

class BMI160 final : public ImuI2CBase
{
public:
    using ImuI2CBase::ImuI2CBase;

    // GYR_RANGE 0x03 (+/-250 deg/s) gives 8 times the +/-2000 deg/s sensitivity: 16.4 * 8 = 131.2 LSB/(deg/s).
    static constexpr ImuProperties rangeProperties() { return {9.80665f / 16384.0f, 1.0f / 131.2f, false}; }

    ImuProperties properties() const override { return rangeProperties(); }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;
};
