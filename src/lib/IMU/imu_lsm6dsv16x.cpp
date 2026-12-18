// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_NATIVE) || (defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32))

#include "imu_lsm6dsv16x.h"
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
constexpr uint8_t WHO_AM_I = 0x0F;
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
uint16_t readLE(const uint8_t *bytes);
}

#if !defined(TARGET_NATIVE)

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

bool LSM6DSV16X::initialize()
{
    if (!detect(WHO_AM_I, 0x70, 0x6A) || !writeRegister(FUNC_CFG_ACCESS, 0x04))
        return false;

    // SW_POR resets the embedded functions as well as the main registers.
    vTaskDelay(pdMS_TO_TICKS(30) + 1);
    fifo = {};
    if (!writeRegister(CTRL3, 0x44) || // BDU, auto-increment
        !writeRegister(CTRL8, 0x01) || // +/-4 g
        !writeRegister(CTRL6, 0x04) || // +/-2000 dps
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
        return PollResult::Error;

    // Bound I2C time and never feed an old backlog to steering as fresh data.
    constexpr size_t maxWords = 12; // Three time slots, 84 bytes on ESP32 Wire
    const size_t count = status[0] | ((status[1] & 1) << 8);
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
        return PollResult::Error;
    bool ready = false;
    for (size_t i = 0; i < size; i += LSM6DSV16XFifo::WORD_SIZE)
        ready |= fifo.add(data + i, sample);
    if (!ready)
        return PollResult::Waiting;
    sample.timestamp = micros();
    return PollResult::Sample;
}

#endif

// -----------------------------------------------------------------------------
// Feature Logic
// -----------------------------------------------------------------------------

bool LSM6DSV16XFifo::add(const uint8_t *word, imu_raw_data_t &sample)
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
            pending.gyro[i] = int16_t(readLE(data + 2*i));
        received |= GYRO;
        break;
    case TAG_ACCEL:
        for (unsigned i = 0; i < 3; ++i)
            pending.accel[i] = int16_t(readLE(data + 2*i));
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
            pending.gyro_bias_dps[i] = int16_t(readLE(data + 2*i)) * 0.004375f;
        received |= BIAS;
        break;
    default:
        return false;
    }
    if (received != (GYRO | ACCEL | ROTATION | BIAS))
        return false;

    received = 0;
    sample = pending;
    sample.sensor = "LSM6DSV16X";
    sample.accel_mps2_per_lsb = 9.80665f * 0.000122f; // +/-4 g
    sample.gyro_dps_per_lsb = 0.070f;               // +/-2000 dps
    sample.hasGyroBias = true;
    return true;
}

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

namespace
{
bool decodeRotation(const uint8_t *data, ImuQuaternion &q)
{
    // AN5763 section 9.6.3: only the vector part is stored. Near a half
    // turn, binary16 rounding can put its length just above one.
    const float x = halfFloat(readLE(data));
    const float y = halfFloat(readLE(data + 2));
    const float z = halfFloat(readLE(data + 4));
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

uint16_t readLE(const uint8_t *bytes)
{
    return bytes[0] | (uint16_t(bytes[1]) << 8);
}
}

#endif
