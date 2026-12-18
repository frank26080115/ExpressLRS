// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#include "devImu.h"

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "imu_bmi160.h"
#include "imu_lsm6dsv16x.h"
#include "imu_mixer.h"
#include "imu_mpu6050.h"
#include "config.h"
#include "CRSFRouter.h"
#include "crsf_protocol.h"
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

static constexpr uint32_t SAMPLE_TIMEOUT_US = 100000;
static constexpr uint32_t STATUS_TIMEOUT_US = 500000;

// -----------------------------------------------------------------------------
// Globals
// -----------------------------------------------------------------------------

extern bool i2c_enabled;

// Only the worker selects and accesses the driver.
static UndetectedImu undetected;
static MPU6050 mpu6050;
static BMI160 bmi160;
static LSM6DSV16X lsm6dsv16x;
static ImuBase *imu = &undetected;
static TaskHandle_t imuTask;
static QueueHandle_t samples;

// Only copy data under the lock. I2C, filtering and JSON run outside it.
static portMUX_TYPE statusLock = portMUX_INITIALIZER_UNLOCKED;
static ImuStatus published;
static uint32_t requestedCalibration;
static ImuQuaternion mounting = {1, 0, 0, 0};
static imu_mixer_t mixerSettings;
static ImuCorrection correctionTerms;
static bool detectedOnce;
static uint32_t firstDetectionUs;

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------

static bool initialize();
static int start();
static int timeout();
static void imu_thread();
static void imu_process_samples();
static void updateDrift(const ImuReading &reading, uint8_t channel, float bias[3]);
static void publish(const ImuStatus &status, const ImuCorrection &terms);

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

device_t IMU_device = {
    .initialize = initialize,
    .start = start,
    .event = nullptr,
    .timeout = timeout,
    .subscribe = EVENT_NONE
};

static bool initialize()
{
    // Attitude and mounting calibration are available even with the mixer off.
    if (!i2c_enabled)
    {
        return false;
    }

    imu_applySettings(*config.GetImuMixer());
    samples = xQueueCreate(8, sizeof(imu_raw_data_t));
    if (!samples)
    {
        return false;
    }

    if (xTaskCreatePinnedToCore([](void *) { imu_thread(); }, "IMU", 4096, nullptr,
                                tskIDLE_PRIORITY + 1, &imuTask, 0) != pdPASS)
    {
        vQueueDelete(samples);
        samples = nullptr;
        return false;
    }

    return true;
}

static int start()
{
    return DURATION_IMMEDIATELY;
}

static int timeout()
{
    // Multiple timeouts during the worker's sleep leave only one poll pending.
    xTaskNotify(imuTask, 0, eNoAction);
    imu_process_samples();
    return 1;
}

// -----------------------------------------------------------------------------
// Feature Logic
// -----------------------------------------------------------------------------

static void imu_thread()
{
    uint32_t lastSampleUs = 0;
    while (true)
    {
        if (xTaskNotifyWait(0, 0, nullptr, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }
        if (imu == &undetected)
        {
            // Prefer the on-chip fusion engine when both kinds are wired.
            if (lsm6dsv16x.initialize())
            {
                imu = &lsm6dsv16x;
            }
            else if (bmi160.initialize())
            {
                imu = &bmi160;
            }
            else if (mpu6050.initialize())
            {
                imu = &mpu6050;
            }
            lastSampleUs = micros();
            if (imu != &undetected)
            {
                portENTER_CRITICAL(&statusLock);
                if (!detectedOnce)
                {
                    detectedOnce = true;
                    firstDetectionUs = lastSampleUs;
                }
                portEXIT_CRITICAL(&statusLock);
            }
        }
        else
        {
            imu_raw_data_t sample = {};
            const auto result = imu->poll(sample);
            if (result == ImuBase::PollResult::Sample)
            {
                // Queue the capability with the measurement. The worker may
                // have switched drivers by the time the main loop consumes it.
                sample.hasInternalAHRS = imu->canPerformAHRS();
                lastSampleUs = sample.timestamp;
                // Drop the new sample if the FIFO is full.
                xQueueSend(samples, &sample, 0);
            }
            else if (result == ImuBase::PollResult::Error || micros() - lastSampleUs >= SAMPLE_TIMEOUT_US)
            {
                // A reset sensor may keep acknowledging I2C without producing data.
                imu = &undetected;
            }
        }
        imu->sleep();
    }
}

static void imu_process_samples()
{
    static ImuStatus status;
    static ImuStillSamples capture;
    static float bias[3];
    ImuReading &reading = status.reading;
    imu_raw_data_t sample;
    while (xQueueReceive(samples, &sample, 0) == pdTRUE)
    {
        portENTER_CRITICAL(&statusLock);
        const uint32_t request = requestedCalibration;
        const ImuQuaternion mount = mounting;
        const imu_mixer_t mixer = mixerSettings;
        portEXIT_CRITICAL(&statusLock);

        uint32_t elapsedUs = sample.timestamp - reading.raw.timestamp;
        if (sample.sensor != reading.raw.sensor || elapsedUs > SAMPLE_TIMEOUT_US)
        {
            // Reset the time base and tilt after detection or an acquisition gap.
            elapsedUs = 0;
            status.calibration = ImuStatus::Calibration::Idle;
            status.calibrationId = request;
            memset(bias, 0, sizeof(bias));
            updateDrift(reading, 0, bias);
        }
        reading.raw = sample;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            reading.accel_mps2[axis] = sample.accel[axis] * sample.accel_mps2_per_lsb;
            // Use the chip's live bias instead of stacking a manual zero on it.
            reading.gyro_dps[axis] = sample.gyroDps(axis) - (sample.hasGyroBias ? 0.0f : bias[axis]);
        }
        imu_update_attitude(reading, mount, elapsedUs);
        if (!sample.hasGyroBias)
            updateDrift(reading, mixer.ch_calibration, bias);

        if (request != status.calibrationId)
        {
            status.calibrationId = request;
            status.calibration = ImuStatus::Calibration::Sampling;
            capture = {};
        }
        if (status.calibration == ImuStatus::Calibration::Sampling)
        {
            const auto result = capture.add(reading);
            if (result == ImuStillSamples::Result::Ready)
            {
                status.mounting = capture.mounting();
                status.calibration = ImuStatus::Calibration::Ready;
            }
            else if (result == ImuStillSamples::Result::Motion)
                status.calibration = ImuStatus::Calibration::Motion;
        }
        status.error = false;
        publish(status, ImuCorrection::prepare(mixer, reading.yaw_rate_dps));
    }
    // Correction expires independently at SAMPLE_TIMEOUT_US. Keep the last
    // orientation for the preview and telemetry until their shared timeout.
    if (!reading.raw.sensor && !status.error)
    {
        portENTER_CRITICAL(&statusLock);
        status.error = detectedOnce && uint32_t(micros() - firstDetectionUs) >= STATUS_TIMEOUT_US;
        portEXIT_CRITICAL(&statusLock);
        if (status.error)
            publish(status, {});
    }
    if (reading.raw.sensor && uint32_t(micros() - reading.raw.timestamp) >= STATUS_TIMEOUT_US)
    {
        reading = {};
        status.error = true;
        status.calibration = ImuStatus::Calibration::Idle;
        publish(status, {});
    }
}

// Run independently of the sampling task so an enabled mixer can report
// a missing IMU even when the I2C bus never started.
void imu_sendTelemetry(uint32_t nowMs)
{
    static constexpr uint32_t intervalMs = 200;
    static uint32_t lastSentMs;
    if (nowMs - lastSentMs < intervalMs || connectionState != connected ||
        !connectionHasModelMatch || !teamraceHasModelMatch || ExpressLRS_currTlmDenom <= 1 ||
        config.GetForceTlmOff() || imumixer_configured_mode() == IMUMIXMODE_OFF)
        return;

    ImuStatus status;
    imu_getStatus(status, false);
    CRSF_MK_FRAME_T(crsf_sensor_attitude_t) frame = {};
    frame.p = imu_crsf_attitude(status.reading, imu_mounting(*config.GetImuMixer()), status.error);
    crsfRouter.SetHeaderAndCrc(&frame.h, CRSF_FRAMETYPE_ATTITUDE, CRSF_FRAME_SIZE(sizeof(frame.p)));
    crsfRouter.deliverMessageTo(CRSF_ADDRESS_RADIO_TRANSMITTER, &frame.h);
    lastSentMs = nowMs;
}

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

// Runtime gyro zeroing needs a low-to-high transition on a live RC link.
// The bias is local to this sensor session and never changes the mounting.
static void updateDrift(const ImuReading &reading, uint8_t channel, float bias[3])
{
    static ImuStillSamples capture;
    static bool armed, sampling;
    if (connectionState != connected || !channel || channel > CRSF_NUM_CHANNELS)
    {
        armed = sampling = false;
        return;
    }
    const uint32_t value = ChannelData[channel - 1];
    if (value > 0 && value < CRSF_CHANNEL_VALUE_MID)
        armed = true;
    if (armed && value > CRSF_CHANNEL_VALUE_MID + (CRSF_CHANNEL_VALUE_MAX - CRSF_CHANNEL_VALUE_MID) / 3)
    {
        armed = false;
        sampling = true;
        capture = {};
    }
    if (sampling)
    {
        const auto result = capture.add(reading);
        sampling = result == ImuStillSamples::Result::Sampling;
        if (result == ImuStillSamples::Result::Ready)
            capture.gyroBias(bias);
    }
}

bool imu_getStatus(ImuStatus &status, bool startCalibration)
{
    portENTER_CRITICAL(&statusLock);
    status = published;
    if (status.reading.raw.sensor && uint32_t(micros() - status.reading.raw.timestamp) >= STATUS_TIMEOUT_US)
    {
        status.reading = {};
        status.error = true;
    }
    const bool busy = requestedCalibration != status.calibrationId ||
                      status.calibration == ImuStatus::Calibration::Sampling;
    const bool accepted = startCalibration && status.reading.raw.sensor && !busy;
    if (accepted)
        ++requestedCalibration;
    if (requestedCalibration != status.calibrationId)
    {
        status.calibrationId = requestedCalibration;
        status.calibration = ImuStatus::Calibration::Sampling;
    }
    portEXIT_CRITICAL(&statusLock);
    return !startCalibration || accepted;
}

void imu_applySettings(const imu_mixer_t &mixer)
{
    const ImuQuaternion mount = imu_mounting(mixer);
    portENTER_CRITICAL(&statusLock);
    mounting = mount;
    mixerSettings = mixer;
    correctionTerms = {};
    portEXIT_CRITICAL(&statusLock);
}

bool imu_getCorrectionTerms(ImuCorrection &terms)
{
    portENTER_CRITICAL(&statusLock);
    const uint32_t timestamp = published.reading.raw.timestamp;
    const bool detected = published.reading.raw.sensor != nullptr;
    terms = correctionTerms;
    portEXIT_CRITICAL(&statusLock);
    return detected && micros() - timestamp <= SAMPLE_TIMEOUT_US;
}

static void publish(const ImuStatus &status, const ImuCorrection &terms)
{
    portENTER_CRITICAL(&statusLock);
    published = status;
    correctionTerms = terms;
    portEXIT_CRITICAL(&statusLock);
}

#endif
