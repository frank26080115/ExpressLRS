// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_NATIVE) || (defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32))

#include "imu_lsmxxx.h"
#include "imu_utils.h"
#include <math.h>

#if !defined(TARGET_NATIVE)
#include <Arduino.h>
#endif

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

namespace
{
// DS13510 table 218. TAG_SENSOR occupies bits 7:3 of each seven-byte word.
constexpr uint8_t TAG_GYRO = 0x01;
constexpr uint8_t TAG_ACCEL = 0x02;
constexpr uint8_t TAG_ROTATION = 0x13;
constexpr uint8_t TAG_BIAS = 0x16;

#if !defined(TARGET_NATIVE)
constexpr uint8_t FUNC_CFG_ACCESS = 0x01;
constexpr uint8_t FIFO_CTRL3 = 0x09;
constexpr uint8_t FIFO_CTRL4 = 0x0A;
constexpr uint8_t CTRL1 = 0x10;
constexpr uint8_t CTRL2 = 0x11;
constexpr uint8_t CTRL3 = 0x12;
constexpr uint8_t CTRL6 = 0x15;
constexpr uint8_t CTRL8 = 0x17;
constexpr uint8_t FIFO_STATUS1 = 0x1B;
constexpr uint8_t FIFO_DATA_OUT_TAG = 0x78;
constexpr uint8_t FIFO_CONTINUOUS = 0x06;
// Embedded function bank
constexpr uint8_t EMB_FUNC_EN_A = 0x04;
constexpr uint8_t EMB_FUNC_FIFO_EN_A = 0x44;
constexpr uint8_t SFLP_ODR = 0x5E;

namespace lsm6dso
{
constexpr uint8_t CTRL1_XL = 0x10;
constexpr uint8_t CTRL2_G = 0x11;
constexpr uint8_t CTRL3_C = 0x12;
constexpr uint8_t STATUS_REG = 0x1E;
constexpr uint8_t OUTX_L_G = 0x22;
constexpr uint8_t BOTH_READY = 0x03;
}

namespace lsm9ds1
{
constexpr uint8_t CTRL_REG1_G = 0x10;
constexpr uint8_t STATUS_REG = 0x17;
constexpr uint8_t OUT_X_L_G = 0x18;
constexpr uint8_t OUT_X_L_XL = 0x28;
constexpr uint8_t CTRL_REG6_XL = 0x20;
constexpr uint8_t CTRL_REG8 = 0x22;
constexpr uint8_t BOTH_READY = 0x03;
}
#endif

// -----------------------------------------------------------------------------
// Types
// -----------------------------------------------------------------------------

enum : uint8_t { GYRO = 1, ACCEL = 2, ROTATION = 4, BIAS = 8 };

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------

bool decodeRotation(const uint8_t *data, ImuQuaternion &q);
float halfFloat(uint16_t bits);
}

#if !defined(TARGET_NATIVE)

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

bool LSM6DSV16X::initialize()
{
    if (!writeRegister(FUNC_CFG_ACCESS, 0x04))
        return false;

    // SW_POR resets the embedded functions as well as the main registers.
    vTaskDelay(pdMS_TO_TICKS(30) + 1);
    fifo = {};
    if (!writeRegister(CTRL3, 0x44) || // BDU, auto-increment
        !writeRegister(CTRL8, 0x01) || // +/-4 g
        !writeRegister(CTRL6, 0x02) || // +/-500 dps
        !writeRegister(CTRL1, 0x07) || // 240 Hz high-performance accelerometer
        !writeRegister(CTRL2, 0x07))   // 240 Hz high-performance gyroscope
        return false;

    // AN5763 tables 23-24: 70 ms plus four gyro samples at 240 Hz.
    vTaskDelay(pdMS_TO_TICKS(90) + 1);
    if (!writeRegister(FUNC_CFG_ACCESS, 0x80))
        return false;

    // DS13510 tables 295 and 323. Preserve the required ones in SFLP_ODR.
    const bool configured = writeRegister(SFLP_ODR, 0x63) &&          // 240 Hz
                            writeRegister(EMB_FUNC_FIFO_EN_A, 0x22) && // game rotation and gyro bias
                            writeRegister(EMB_FUNC_EN_A, 0x02);       // SFLP_GAME_EN
    // Return to the main bank even if an embedded register write failed.
    return writeRegister(FUNC_CFG_ACCESS, 0) && configured &&
           writeRegister(FIFO_CTRL3, 0x77) && // Both raw sensors at the fusion rate
           writeRegister(FIFO_CTRL4, FIFO_CONTINUOUS);
}

ImuBase::PollResult LSM6DSV16X::poll(imu_raw_data_t &sample)
{
    uint8_t status[2];
    if (!readRegister(FIFO_STATUS1, status, sizeof(status)))
    {
        fifo = {};
        return PollResult::Error;
    }

    // Bound I2C time and never feed an old backlog to steering as fresh data.
    constexpr size_t maxWords = 12; // Three time slots, 84 bytes on ESP32 Wire
    const size_t count = imu_readU16LE(status) & 0x01FF;
    if (count > maxWords || (status[1] & 0x48)) // FIFO_OVR_IA or FIFO_OVR_LATCHED
    {
        fifo = {};
        return writeRegister(FIFO_CTRL4, 0) && writeRegister(FIFO_CTRL4, FIFO_CONTINUOUS)
                   ? PollResult::Waiting : PollResult::Error;
    }
    if (!count)
        return PollResult::Waiting;

    // FIFO reads automatically wrap from Z_H to TAG. Keep the latest complete slot.
    uint8_t data[maxWords * LSM6DSV16XFifo::WORD_SIZE];
    const size_t size = count * LSM6DSV16XFifo::WORD_SIZE;
    if (!readRegister(FIFO_DATA_OUT_TAG, data, size))
    {
        fifo = {}; // A short read can leave a partial slot. Resume on a complete set.
        return PollResult::Error;
    }
    bool ready = false;
    for (size_t i = 0; i < size; i += LSM6DSV16XFifo::WORD_SIZE)
        ready |= fifo.append(data + i, sample);
    if (!ready)
        return PollResult::Waiting;
    sample.timestamp = micros();
    return PollResult::Sample;
}

bool LSM6DSO::initialize()
{
    using namespace lsm6dso;
    if (!writeRegister(CTRL3_C, 0x01)) // SW_RESET
        return false;
    vTaskDelay(pdMS_TO_TICKS(10) + 1);

    uint8_t control;
    if (!readRegister(CTRL3_C, &control, 1) || (control & 0x01) ||
        !writeRegister(CTRL3_C, 0x44) ||  // BDU and auto-increment
        !writeRegister(CTRL1_XL, 0x58) || // 208 Hz, +/-4 g
        !writeRegister(CTRL2_G, 0x54))    // 208 Hz, +/-500 deg/s
        return false;

    // Allow gyro startup, then release any data latched during settling.
    vTaskDelay(pdMS_TO_TICKS(40) + 1);
    uint8_t discard[12];
    return readRegister(OUTX_L_G, discard, sizeof(discard));
}

ImuBase::PollResult LSM6DSO::poll(imu_raw_data_t &sample)
{
    using namespace lsm6dso;
    uint8_t status;
    if (!readRegister(STATUS_REG, &status, 1))
        return PollResult::Error;
    if ((status & BOTH_READY) != BOTH_READY)
        return PollResult::Waiting;

    // The gyro and accelerometer outputs are contiguous at 0x22 through 0x2D.
    uint8_t data[12];
    if (!readRegister(OUTX_L_G, data, sizeof(data)))
        return PollResult::Error;

    sample.timestamp = micros();
    decodeSample(m_sensor, data, sample);
    return PollResult::Sample;
}

bool LSM9DS1::initialize()
{
    using namespace lsm9ds1;
    if (!writeRegister(CTRL_REG8, 0x05)) // SW_RESET with auto-increment
        return false;
    vTaskDelay(pdMS_TO_TICKS(10) + 1);

    // Write CTRL_REG1_G last to start both sensors at the same rate.
    uint8_t control;
    if (!readRegister(CTRL_REG8, &control, 1) || (control & 0x01) ||
        !writeRegister(CTRL_REG8, 0x44) ||    // BDU, auto-increment, little endian
        !writeRegister(CTRL_REG6_XL, 0x90) || // 238 Hz, +/-4 g
        !writeRegister(CTRL_REG1_G, 0x8A))    // 238 Hz, +/-500 deg/s, default LPF1 output
        return false;

    // DocID025715 tables 11 and 12: discard four complete pairs at 238 Hz.
    startupSamples = 4;
    return true;
}

ImuBase::PollResult LSM9DS1::poll(imu_raw_data_t &sample)
{
    using namespace lsm9ds1;
    uint8_t status;
    if (!readRegister(STATUS_REG, &status, 1))
        return PollResult::Error;
    if ((status & BOTH_READY) != BOTH_READY)
        return PollResult::Waiting;

    // Address each bank explicitly. Do not depend on a burst wrapping from
    // gyro Z to accel X across the intervening control registers.
    uint8_t data[12];
    if (!readRegister(OUT_X_L_G, data, 6) || !readRegister(OUT_X_L_XL, data + 6, 6))
        return PollResult::Error;
    if (startupSamples)
    {
        --startupSamples;
        return PollResult::Waiting;
    }

    sample.timestamp = micros();
    sample.sensor = ImuSensor::LSM9DS1;
    sample.hasGyroBias = false;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.gyro[axis] = imu_readI16LE(data + 2 * axis);
        sample.accel[axis] = imu_readI16LE(data + 6 + 2 * axis);
    }
    return PollResult::Sample;
}

#endif

// -----------------------------------------------------------------------------
// Feature Logic
// -----------------------------------------------------------------------------

bool LSM6DSV16XFifo::append(const uint8_t *word, imu_raw_data_t &sample)
{
    const uint8_t counter = (word[0] >> 1) & 3;
    if (slot != counter)
    {
        received = 0;
        slot = counter;
    }
    const uint8_t *data = word + 1;
    switch (word[0] >> 3)
    {
    case TAG_GYRO:
        for (unsigned i = 0; i < 3; ++i)
            pending.gyro[i] = imu_readI16LE(data + 2*i);
        received |= GYRO;
        break;
    case TAG_ACCEL:
        for (unsigned i = 0; i < 3; ++i)
            pending.accel[i] = imu_readI16LE(data + 2*i);
        received |= ACCEL;
        break;
    case TAG_ROTATION:
        if (!decodeRotation(data, pending.attitude))
        {
            received = 0;
            return false;
        }
        received |= ROTATION;
        break;
    case TAG_BIAS:
        // SFLP always reports bias at +/-125 dps, independently of CTRL6.
        for (unsigned i = 0; i < 3; ++i)
            pending.gyro_bias_dps[i] = imu_readI16LE(data + 2*i) * 0.004375f;
        received |= BIAS;
        break;
    default:
        return false;
    }
    if (received != (GYRO | ACCEL | ROTATION | BIAS))
        return false;

    received = 0;
    sample = pending;
    sample.sensor = ImuSensor::LSM6DSV16X;
    sample.hasGyroBias = true;
    return true;
}

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

void LSM6DSO::decodeSample(ImuSensor sensor, const uint8_t (&data)[12], imu_raw_data_t &sample)
{
    sample.sensor = sensor;
    sample.hasGyroBias = false;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.gyro[axis] = imu_readI16LE(data + 2 * axis);
        sample.accel[axis] = imu_readI16LE(data + 6 + 2 * axis);
    }
}

namespace
{
bool decodeRotation(const uint8_t *data, ImuQuaternion &q)
{
    // AN5763 section 9.6.3: only the vector part is stored. Near a half
    // turn, binary16 rounding can put its length just above one.
    const float x = halfFloat(imu_readU16LE(data));
    const float y = halfFloat(imu_readU16LE(data + 2));
    const float z = halfFloat(imu_readU16LE(data + 4));
    const float length2 = x*x + y*y + z*z;
    if (!isfinite(length2) || length2 > 1.002f)
        return false;
    q = {sqrtf(fmaxf(0, 1 - length2)), x, y, z};
    if (length2 > 1)
        q = q.normalized();
    return true;
}

// -----------------------------------------------------------------------------
// Small Helpers
// -----------------------------------------------------------------------------

// Decode IEEE binary16, including subnormal values close to zero.
float halfFloat(uint16_t bits)
{
    const int exponent = (bits >> 10) & 31;
    const int fraction = bits & 1023;
    if (exponent == 31)
        return NAN;
    const float value = exponent ? ldexpf(1024 + fraction, exponent - 25)
                                 : ldexpf(fraction, -24);
    return bits & 0x8000 ? -value : value;
}
}

#endif
