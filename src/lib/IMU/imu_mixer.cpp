// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#include "imu_mixer.h"

#if defined(TARGET_NATIVE) || (defined(TARGET_RX) && defined(PLATFORM_ESP32) && defined(BUILD_SHREW_IMU))
#include "crsf_protocol.h"
#include <math.h>

#if defined(TARGET_RX) && defined(PLATFORM_ESP32) && defined(BUILD_SHREW_IMU)
#include "config.h"
#include "CustomMixer.h"
#include "devImu.h"
#endif

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

// 10% of the standard CRSF stick travel from center, rounded to 82 counts.
static constexpr int32_t STEERING_10_PERCENT = (CRSF_CHANNEL_VALUE_MAX - CRSF_CHANNEL_VALUE_MIN + 10) / 20;
static constexpr float STEERING_RATE_LIMIT_DPS = 500.0f;
static constexpr float FULL_GAIN = 1000.0f;

#if defined(TARGET_RX) && defined(PLATFORM_ESP32) && defined(BUILD_SHREW_IMU)

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------

static bool validChannel(uint8_t channel);
static uint32_t clampChannel(int32_t value);

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

// Only steering correction follows the runtime switch. Keep reporting attitude
// and sensor faults while the driver has correction switched off.
uint8_t imumixer_active_mode()
{
    const imu_mixer_t &mixer = *config.GetImuMixer();
    if (mixer.ch_switch)
    {
        if (!validChannel(mixer.ch_switch))
            return IMUMIXMODE_OFF;
        const uint32_t value = ChannelDataMixed[mixer.ch_switch - 1];
        if (value == CRSF_CHANNEL_VALUE_UNSET || value <= CRSF_CHANNEL_VALUE_MID)
            return IMUMIXMODE_OFF;
    }
    return imumixer_configured_mode();
}

uint8_t imumixer_configured_mode()
{
    const imu_mixer_t &mixer = *config.GetImuMixer();
    if (mixer.imu_mix_mode == IMUMIXMODE_POST)
        return IMUMIXMODE_POST;

#ifdef BUILD_CUSTOM_MIXER
    if (mixer.imu_mix_mode == IMUMIXMODE_PRE)
    {
        const custom_mixer_t &drive = *config.GetCustomMixer();
        if (validChannel(drive.ch_throttle) && validChannel(drive.ch_steering) &&
            drive.ch_left <= CRSF_NUM_CHANNELS && drive.ch_right <= CRSF_NUM_CHANNELS &&
            (drive.ch_left || drive.ch_right))
            return IMUMIXMODE_PRE;
    }
#endif
    return IMUMIXMODE_OFF;
}

void imumixer_premix()
{
    const custom_mixer_t &drive = *config.GetCustomMixer();
    const uint32_t throttle = ChannelDataMixed[drive.ch_throttle - 1];
    uint32_t &steering = ChannelDataMixed[drive.ch_steering - 1];
    if (throttle == CRSF_CHANNEL_VALUE_UNSET || steering == CRSF_CHANNEL_VALUE_UNSET)
        return;

    const int32_t correction = imumixer_getCorrection(int32_t(throttle) - CRSF_CHANNEL_VALUE_MID,
                                                     int32_t(steering) - CRSF_CHANNEL_VALUE_MID);
    if (correction)
        steering = clampChannel(int32_t(steering) + correction);
}

void imumixer_postmix()
{
    const imu_mixer_t &mixer = *config.GetImuMixer();
    uint8_t leftChannel = mixer.ch_left;
    uint8_t rightChannel = mixer.ch_right;
#ifdef BUILD_CUSTOM_MIXER
    const custom_mixer_t &drive = *config.GetCustomMixer();
    if (!leftChannel)
        leftChannel = drive.ch_left;
    if (!rightChannel)
        rightChannel = drive.ch_right;
#endif
    if (!validChannel(leftChannel) || !validChannel(rightChannel) || leftChannel == rightChannel)
        return;

    uint32_t &left = ChannelDataMixed[leftChannel - 1];
    uint32_t &right = ChannelDataMixed[rightChannel - 1];
    if (left == CRSF_CHANNEL_VALUE_UNSET || right == CRSF_CHANNEL_VALUE_UNSET)
        return;

    // Invert the arcade mixer: left = throttle + steering, right = throttle - steering.
    const int32_t l = int32_t(left) - CRSF_CHANNEL_VALUE_MID;
    const int32_t r = int32_t(right) - CRSF_CHANNEL_VALUE_MID;
    const int32_t correction = imumixer_getCorrection((l + r) / 2, (l - r) / 2);
    if (correction)
    {
        // Add just the steering delta to preserve throttle and odd channel counts.
        left = clampChannel(int32_t(left) + correction);
        right = clampChannel(int32_t(right) - correction);
    }
}

#endif

// -----------------------------------------------------------------------------
// Feature Logic
// -----------------------------------------------------------------------------

// Both inputs are signed CRSF counts relative to center.
int32_t ImuCorrection::calculate(int32_t throttle, int32_t steering) const
{
    const int32_t movement = abs(throttle) + abs(steering);
    if (!gain || movement <= start)
        return 0;

    // Resolve false steering error at gyro saturation by capping only the
    // intended rate in the error calculation. The movement ramp and original
    // channel retain full stick travel, including when correction is bypassed.
    const float intended = fmaxf(-maxIntendedSteering, fminf(steering, maxIntendedSteering));
    float correction = (intended - measuredSteering) * (gain / FULL_GAIN);
    // Equal or reversed thresholds give a step immediately above the deadzone.
    if (movement < maximum)
        correction *= float(movement - start) / (maximum - start);

    // More than the entire extended channel range cannot change the clamped output.
    constexpr int32_t limit = CRSF_CHANNEL_VALUE_EXT_MAX - CRSF_CHANNEL_VALUE_EXT_MIN;
    if (correction > limit) return limit;
    if (correction < -limit) return -limit;
    return int32_t(roundf(correction));
}

ImuCorrection ImuCorrection::prepare(const imu_mixer_t &mixer, float yawRateDps)
{
    const float rateAt10 = mixer.steering_intention_rate;
    if (!mixer.correction_gain || !isfinite(rateAt10) || rateAt10 == 0)
        return {};

    // With +Z up, positive yaw is a left turn. Positive steering speeds up
    // the left wheel and slows the right, so a right turn is positive here.
    const float measured = -yawRateDps * STEERING_10_PERCENT / rateAt10;
    if (!isfinite(measured))
        return {};

    const float maxIntended = STEERING_RATE_LIMIT_DPS * STEERING_10_PERCENT / fabsf(rateAt10);
    return {measured, maxIntended, mixer.correction_gain,
            mixer.movement_intention_start, mixer.movement_intention_max};
}

#if defined(TARGET_RX) && defined(PLATFORM_ESP32) && defined(BUILD_SHREW_IMU)

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

int32_t imumixer_getCorrection(int32_t throttle, int32_t steering)
{
    ImuCorrection terms;
    return imu_getCorrectionTerms(terms) ? terms.calculate(throttle, steering) : 0;
}

// -----------------------------------------------------------------------------
// Small Helpers
// -----------------------------------------------------------------------------

static uint32_t clampChannel(int32_t value)
{
    if (value < CRSF_CHANNEL_VALUE_MIN)
        return CRSF_CHANNEL_VALUE_MIN;
    if (value > CRSF_CHANNEL_VALUE_MAX)
        return CRSF_CHANNEL_VALUE_MAX;
    return value;
}

static bool validChannel(uint8_t channel)
{
    return channel && channel <= CRSF_NUM_CHANNELS;
}

#endif
#endif
