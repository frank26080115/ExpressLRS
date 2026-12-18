#pragma once

#include "imu_base.h"

// A FIFO read can end partway through a time slot. Only publish a slot once
// the gyro, accelerometer, game rotation and gyro bias have all arrived.
class LSM6DSV16XFifo
{
public:
    static constexpr size_t WORD_SIZE = 7;
    bool add(const uint8_t *word, imu_raw_data_t &sample);

private:
    imu_raw_data_t pending = {};
    uint8_t slot = 0;
    uint8_t received = 0;
};

class LSM6DSV16X final : public ImuI2CBase
{
public:
    bool canPerformAHRS() const override { return true; }
    bool initialize() override;
    PollResult poll(imu_raw_data_t &sample) override;

private:
    LSM6DSV16XFifo fifo;
};
