#pragma once

#include <stdint.h>
#include <stddef.h>

struct imu_raw_data_t
{
    const char *sensor; // Static name belonging to the driver that captured this sample.
    uint32_t timestamp; // microseconds at acquisition
    int16_t accel[3];
    int16_t gyro[3];
    // A queued sample can outlive the active driver selection.
    float accel_mps2_per_lsb;
    float gyro_dps_per_lsb;
};

class ImuBase
{
public:
    enum class PollResult { Waiting, Sample, Error };

    // The undetected state produces no samples and sleeps between probes.
    virtual PollResult poll(imu_raw_data_t &) { return PollResult::Waiting; }
    virtual void sleep() const;
};

class UndetectedImu final : public ImuBase {};

class ImuI2CBase : public ImuBase
{
public:
    virtual bool initialize() = 0;
    PollResult poll(imu_raw_data_t &sample) override = 0;
    void sleep() const override;

protected:
    bool detect(uint8_t idRegister, uint8_t expectedId);
    bool readRegister(uint8_t reg, uint8_t *data, size_t size) const;
    bool writeRegister(uint8_t reg, uint8_t value) const;

private:
    uint8_t m_address = 0;
};
