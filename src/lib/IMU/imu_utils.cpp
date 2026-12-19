// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_NATIVE) || (defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32))

#include "imu_utils.h"
#include "MahonyAHRS.h"
#include <math.h>

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------

static ImuQuaternion levelRotation(const float a[3]);
static ImuQuaternion robotToWorld(const ImuQuaternion &q, const ImuQuaternion &m);
static float yawRadians(const ImuQuaternion &q);
static int16_t encodeAngle(float radians);

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

uint32_t imu_attitude_interval(const ImuReading &previous, const imu_raw_data_t &sample)
{
    const imu_raw_data_t &last = previous.raw;
    const uint32_t localUs = sample.timestamp - last.timestamp;
    if (!last.hasSensor() || last.sensor != sample.sensor || localUs > IMU_SAMPLE_TIMEOUT_US)
        return 0; // Re-level after a local acquisition gap, regardless of sensor time.

    // I2C scheduling jitter used to change the time integrated by Mahony.
    // Resolve it with the sensor's sample interval when available. A repeated
    // or reset counter falls back to local time and never changes link health.
    if (!previous.properties.hasInternalAHRS && sample.sensorTickUs && sample.sensorTickUs == last.sensorTickUs)
    {
        const uint16_t ticks = uint16_t(sample.sensorTime - last.sensorTime);
        const uint32_t sensorUs = uint32_t(ticks) * sample.sensorTickUs;
        if (sensorUs && sensorUs <= IMU_SAMPLE_TIMEOUT_US)
            return sensorUs;
    }
    return localUs;
}

void imu_update_attitude(ImuReading &reading, const ImuQuaternion &mount, uint32_t elapsedUs)
{
    constexpr float degToRad = 0.01745329252f;
    const float *a = reading.accel_mps2;
    const float *g = reading.gyro_dps;
    if (reading.properties.hasInternalAHRS)
    {
        reading.quaternion = reading.raw.attitude;
    }
    else
    {
        if (elapsedUs == 0)
        {
            const ImuQuaternion initial = levelRotation(a);
            MahonyAHRSreset(initial.w, initial.x, initial.y, initial.z);
        }
        else
        {
            MahonyAHRSupdateIMU(g[0]*degToRad, g[1]*degToRad, g[2]*degToRad,
                                a[0], a[1], a[2], elapsedUs * 1e-6f);
        }
        reading.quaternion = {q0, q1, q2, q3};
    }

    reading.yaw_deg = yawRadians(robotToWorld(reading.quaternion, mount)) / degToRad;
    const ImuQuaternion &m = mount;
    // Project gyro onto robot +Z directly, avoiding heading wrap at +/-180.
    reading.yaw_rate_dps = 2*(m.x*m.z - m.w*m.y)*g[0] + 2*(m.y*m.z + m.w*m.x)*g[1]
                         + (1 - 2*(m.x*m.x + m.y*m.y))*g[2];
}

crsf_sensor_attitude_t imu_crsf_attitude(const ImuReading &reading, const ImuQuaternion &mount, bool error)
{
    if (error || !reading.raw.hasSensor())
    {
        // Outside the physical angle range, for EdgeTX logical switches.
        const int16_t fault = htobe16(error ? INT16_MIN : INT16_MAX);
        return {fault, fault, fault};
    }

    const ImuQuaternion q = robotToWorld(reading.quaternion, mount).normalized();
    const float sinPitch = 2*(q.w*q.y - q.z*q.x);
    const float pitch = asinf(fmaxf(-1, fminf(1, sinPitch)));
    const float roll = atan2f(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y));
    return {encodeAngle(pitch), encodeAngle(roll), encodeAngle(yawRadians(q))};
}

// -----------------------------------------------------------------------------
// Feature Logic
// -----------------------------------------------------------------------------

ImuStillSamples::Result ImuStillSamples::add(const ImuReading &reading, float gyroLimitDps, const float *zeroDps)
{
    if (!count)
        startUs = reading.raw.timestamp;

    float gyro[3];
    for (unsigned i = 0; i < 3; ++i)
        gyro[i] = reading.raw.gyroDps(i, reading.properties);
    if (check(reading.accel_mps2, gyro, gyroLimitDps, zeroDps) == Result::Motion)
        return Result::Motion;
    return reading.raw.timestamp - startUs >= 1000000U && count >= 50 ? Result::Ready : Result::Sampling;
}

// Compare 50 ms averages during desk calibration. One noisy reading among
// hundreds should not veto a stationary capture. RC zeroing keeps its strict checks.
ImuStillSamples::Result ImuStillSamples::addFiltered(const ImuReading &reading, float gyroLimitDps, const float *zeroDps)
{
    const uint32_t now = reading.raw.timestamp;
    if (!samples)
        startUs = blockStart = now;
    ++samples;
    ++blockCount;
    for (unsigned i = 0; i < 3; ++i)
    {
        blockAccel[i] += reading.accel_mps2[i];
        blockGyro[i] += reading.raw.gyroDps(i, reading.properties);
    }
    if (now - blockStart < 50000U)
        return Result::Sampling;
    for (unsigned i = 0; i < 3; ++i)
    {
        blockAccel[i] /= blockCount;
        blockGyro[i] /= blockCount;
    }
    if (check(blockAccel, blockGyro, gyroLimitDps, zeroDps) == Result::Motion)
        return Result::Motion;
    for (unsigned i = 0; i < 3; ++i)
        blockAccel[i] = blockGyro[i] = 0;
    blockStart = now;
    blockCount = 0;
    return now - startUs >= 1000000U && samples >= 50 ? Result::Ready : Result::Sampling;
}

ImuStillSamples::Result ImuStillSamples::check(const float accel[3], const float gyro[3], float gyroLimitDps, const float *zeroDps)
{
    float accel2 = 0, gyro2 = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        const float a = accel[i];
        const float g = gyro[i];
        if (count && fabsf(a - accelSum[i] / count) > 0.6f)
            failure = "Acceleration changed by more than 0.6 m/s².";
        else if (count && fabsf(g - gyroSum[i] / count) > 1.5f)
            failure = "Gyro rate changed by more than 1.5 deg/s.";
        if (failure)
            return Result::Motion;
        accel2 += a*a;
        // Keep absolute rates in the average so a repeat zero replaces the old bias.
        const float residual = g - (zeroDps ? zeroDps[i] : 0.0f);
        gyro2 += residual*residual;
        accelSum[i] += a;
        gyroSum[i] += g;
    }
    // Mounting uses the direction of gravity. Allow 15% magnitude error
    // in filtered desk captures, keeping RC zeroing's original limits.
    const float minGravity = samples ? 0.85f * 9.80665f : 9.0f;
    const float maxGravity = samples ? 1.15f * 9.80665f : 10.6f;
    if (accel2 < minGravity*minGravity || accel2 > maxGravity*maxGravity)
    {
        gravity = sqrtf(accel2);
        failure = "Gravity reading outside the accepted range.";
    }
    else if (gyro2 > gyroLimitDps*gyroLimitDps)
        failure = zeroDps ? "Gyro rate exceeds 1.5 deg/s after zeroing." : "Gyro rate too high before mounting calibration.";
    if (failure)
        return Result::Motion;
    ++count;
    return Result::Sampling;
}

ImuQuaternion imu_mounting(const imu_mixer_t &mixer)
{
    constexpr float s = 0.70710678f; // sin(45 degrees) = cos(45 degrees)
    switch (mixer.preset_orientation)
    {
    case IMU_Z_UP:   return {1, 0, 0, 0};
    case IMU_Z_DOWN: return {0, 1, 0, 0};
    case IMU_X_UP:   return {s, 0, -s, 0};
    case IMU_X_DOWN: return {s, 0, s, 0};
    case IMU_Y_UP:   return {s, s, 0, 0};
    case IMU_Y_DOWN: return {s, -s, 0, 0};
    case IMU_CUSTOM:
        return ImuQuaternion{mixer.calibration_quaternion[0], mixer.calibration_quaternion[1],
                             mixer.calibration_quaternion[2], mixer.calibration_quaternion[3]}.normalized();
    }
    return {1, 0, 0, 0};
}

ImuQuaternion ImuStillSamples::mounting() const
{
    return levelRotation(accelSum);
}

void ImuStillSamples::gyroBias(float bias[3]) const
{
    for (unsigned i = 0; i < 3; ++i)
        bias[i] = gyroSum[i] / count;
}

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

// A stationary accelerometer measures up. Gravity determines tilt but cannot
// determine a compass heading. Rotate the measured up vector to robot +Z.
static ImuQuaternion levelRotation(const float a[3])
{
    const float x = a[0], y = a[1], z = a[2];
    const float length = sqrtf(x*x + y*y + z*z);
    if (z < -0.999f * length)
    {
        // Near upside down, start with the same X half-turn as the Z-down preset.
        return ImuQuaternion{y, length - z, 0, x}.normalized();
    }
    return ImuQuaternion{length + z, y, -x, 0}.normalized();
}

// Robot to world = sensor to world * inverse(sensor to robot).
static ImuQuaternion robotToWorld(const ImuQuaternion &q, const ImuQuaternion &m)
{
    return {
        q.w*m.w + q.x*m.x + q.y*m.y + q.z*m.z,
        q.x*m.w - q.w*m.x - q.y*m.z + q.z*m.y,
        q.y*m.w - q.w*m.y - q.z*m.x + q.x*m.z,
        q.z*m.w - q.w*m.z - q.x*m.y + q.y*m.x
    };
}

ImuQuaternion ImuQuaternion::normalized() const
{
    const float norm = sqrtf(w*w + x*x + y*y + z*z);
    if (!isfinite(norm) || norm < 1e-6f)
        return {1, 0, 0, 0};
    return {w/norm, x/norm, y/norm, z/norm};
}

// -----------------------------------------------------------------------------
// Small Helpers
// -----------------------------------------------------------------------------

static int16_t encodeAngle(float radians)
{
    // EdgeTX ignores 0xFFFF. Send zero for the tiny angle that rounds to -1.
    const int16_t value = int16_t(roundf(radians * 10000.0f));
    return value == -1 ? 0 : htobe16(value);
}

static float yawRadians(const ImuQuaternion &q)
{
    return atan2f(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z));
}

uint32_t imu_readU32LE(const uint8_t *bytes)
{
    return imu_readU16LE(bytes) | (uint32_t(imu_readU16LE(bytes + 2)) << 16);
}

uint32_t imu_readU24LE(const uint8_t *bytes)
{
    return imu_readU16LE(bytes) | (uint32_t(bytes[2]) << 16);
}

uint16_t imu_readU16LE(const uint8_t *bytes)
{
    return bytes[0] | (uint16_t(bytes[1]) << 8);
}

int16_t imu_readI16LE(const uint8_t *bytes)
{
    return static_cast<int16_t>(imu_readU16LE(bytes));
}

int16_t imu_readI16BE(const uint8_t *bytes)
{
    return static_cast<int16_t>((uint16_t(bytes[0]) << 8) | bytes[1]);
}

#endif
