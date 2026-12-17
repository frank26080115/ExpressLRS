#pragma once

#include "imu_base.h"

class MPU6050 final : public ImuI2CBase
{
public:
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;
};
