// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#include "devImu.h"

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "imu_base.h"
#include "imu_mixer.h"
#include "config.h"
#include "CRSFRouter.h"
#include "crsf_protocol.h"
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

// -----------------------------------------------------------------------------
// Globals
// -----------------------------------------------------------------------------

extern bool i2c_enabled;

static TaskHandle_t imuTask;
static QueueHandle_t samples;

// Only copy data under the lock. I2C, filtering and JSON run outside it.
static portMUX_TYPE statusLock = portMUX_INITIALIZER_UNLOCKED;
static ImuStatus published;
static uint32_t requestedCalibration;
static ImuQuaternion mounting = {1, 0, 0, 0};
static imu_mixer_t mixerSettings;
static ImuCorrection correctionTerms;
static ImuProperties sensorProperties;
static ImuSensor detectedSensor = ImuSensor::Undetected;
static uint32_t firstDetectionUs;

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------

static bool initialize();
static int start();
static int timeout();
static void imu_thread();
static void imu_process_samples();
static void updateMounting(ImuStatus &status, uint32_t request, float bias[3]);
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
    UndetectedImu undetected;
    std::unique_ptr<ImuI2CBase> installed;
    ImuBase *imu = &undetected;
    uint32_t lastSampleUs = 0;
    while (true)
    {
        if (xTaskNotifyWait(0, 0, nullptr, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }
        // One failed transfer used to stop polling and lose the gyro zero.
        // Keep polling through errors and empty reads. Only five seconds
        // without a complete local acquisition warrants reinitialization.
        if (imu == &undetected || uint32_t(micros() - lastSampleUs) >= IMU_RECOVERY_TIMEOUT_US)
        {
            if (!installed)
            {
                installed = ImuI2CBase::create();
                if (installed)
                {
                    const ImuProperties properties = installed->properties();
                    const uint32_t now = micros();
                    portENTER_CRITICAL(&statusLock);
                    sensorProperties = properties;
                    firstDetectionUs = now;
                    detectedSensor = installed->sensor();
                    portEXIT_CRITICAL(&statusLock);
                }
            }
            // The IMU is fixed for this boot. Retry initialization at its
            // original address after an error, without rescanning the bus.
            if (installed && installed->initialize())
            {
                imu = installed.get();
                lastSampleUs = micros();
            }
            else
            {
                imu = &undetected; // Back off for one second only after a failed probe or initialization.
            }
        }
        else
        {
            imu_raw_data_t sample = {};
            const auto result = imu->poll(sample);
            if (result == ImuBase::PollResult::Sample)
            {
                lastSampleUs = sample.timestamp;
                // Drop the new sample if the FIFO is full.
                xQueueSend(samples, &sample, 0);
            }
        }
        imu->sleep();
    }
}

static void imu_process_samples()
{
    static ImuStatus status;
    static float bias[3];
    static ImuSensor biasSensor = ImuSensor::Undetected;
    ImuReading &reading = status.reading;
    imu_raw_data_t sample;
    while (xQueueReceive(samples, &sample, 0) == pdTRUE)
    {
        portENTER_CRITICAL(&statusLock);
        const uint32_t request = requestedCalibration;
        const ImuQuaternion mount = mounting;
        const imu_mixer_t mixer = mixerSettings;
        if (reading.raw.sensor != sample.sensor)
            reading.properties = sensorProperties;
        portEXIT_CRITICAL(&statusLock);

        // Keep the last sensor ID separately because the UI timeout clears
        // reading.raw. A gap cancels an unfinished capture but a completed
        // gyro zero survives reconnecting to the same sensor.
        if (sample.sensor != biasSensor)
        {
            biasSensor = sample.sensor;
            memset(bias, 0, sizeof(bias));
        }
        const uint32_t elapsedUs = imu_attitude_interval(reading, sample);
        if (!elapsedUs)
        {
            status.calibration = ImuStatus::Calibration::Idle;
            status.calibrationId = request;
            updateDrift(reading, 0, bias);
        }
        reading.raw = sample;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            reading.accel_mps2[axis] = sample.accel[axis] * reading.properties.accel_mps2_per_lsb;
            // Use the chip's live bias instead of stacking a manual zero on it.
            reading.gyro_dps[axis] = sample.gyroDps(axis, reading.properties) - (sample.hasGyroBias ? 0.0f : bias[axis]);
        }
        imu_update_attitude(reading, mount, elapsedUs);
        if (request != status.calibrationId || status.calibrating())
            updateMounting(status, request, bias);
        else if (!sample.hasGyroBias)
            updateDrift(reading, mixer.ch_calibration, bias);
        status.error = false;
        publish(status, ImuCorrection::prepare(mixer, reading.yaw_rate_dps));
    }
    // Correction expires independently at IMU_SAMPLE_TIMEOUT_US. Keep the last
    // orientation for the preview and telemetry until their shared timeout.
    if (!reading.raw.hasSensor() && !status.error)
    {
        portENTER_CRITICAL(&statusLock);
        status.error = detectedSensor != ImuSensor::Undetected && uint32_t(micros() - firstDetectionUs) >= IMU_STATUS_TIMEOUT_US;
        portEXIT_CRITICAL(&statusLock);
        if (status.error)
            publish(status, {});
    }
    if (reading.raw.hasSensor() && uint32_t(micros() - reading.raw.timestamp) >= IMU_STATUS_TIMEOUT_US)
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

static void updateMounting(ImuStatus &status, uint32_t request, float bias[3])
{
    using Stage = ImuStatus::Calibration;
    static ImuStillSamples capture;
    static float candidate[3];
    const ImuReading &reading = status.reading;
    if (request != status.calibrationId)
    {
        updateDrift(reading, 0, bias); // Cancel any competing RC capture.
        status.calibrationId = request;
        status.calibration = status.firstStage();
        capture = {};
    }

    // A stationary gyro can exceed the usual 5 deg/s motion threshold.
    // During the explicit web calibration assume a steady offset is drift.
    // Retain gravity and variation checks, and reject gross rotation.
    const bool zeroing = status.calibration == Stage::Zeroing;
    const float limit = zeroing ? 30.0f : (reading.raw.hasGyroBias ? 5.0f : 1.5f);
    const auto result = capture.addFiltered(reading, limit, zeroing || reading.raw.hasGyroBias ? nullptr : candidate);
    if (result == ImuStillSamples::Result::Motion)
    {
        status.calibrationFailure = capture.failure;
        status.failedGravity = capture.gravity;
        status.calibration = Stage::Motion;
    }
    else if (result == ImuStillSamples::Result::Ready)
    {
        if (zeroing)
        {
            capture.gyroBias(candidate);
            capture = {};
            status.calibration = Stage::Sampling;
            return;
        }
        // Commit only after a second, independent window confirms the zero.
        // A bump or interrupted capture leaves the previous session bias intact.
        if (!reading.raw.hasGyroBias)
            memcpy(bias, candidate, sizeof(candidate));
        status.mounting = capture.mounting();
        status.calibration = Stage::Ready;
    }
}

// Runtime gyro zeroing needs a low-to-high transition on a live RC link.
// The bias is local to this sensor session and never changes the mounting.
static void updateDrift(const ImuReading &reading, uint8_t channel, float bias[3])
{
    static ImuStillSamples capture;
    static bool armed, sampling;
    const uint32_t value = channel && channel <= CRSF_NUM_CHANNELS ? ChannelData[channel - 1] : CRSF_CHANNEL_VALUE_UNSET;
    if (connectionState != connected || !connectionHasModelMatch || !teamraceHasModelMatch ||
        value == CRSF_CHANNEL_VALUE_UNSET)
    {
        armed = sampling = false;
        return;
    }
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
    status.detectedSensor = detectedSensor;
    if (status.reading.raw.hasSensor() && uint32_t(micros() - status.reading.raw.timestamp) >= IMU_STATUS_TIMEOUT_US)
    {
        status.reading = {};
        status.error = true;
    }
    const bool busy = requestedCalibration != status.calibrationId || status.calibrating();
    const bool accepted = startCalibration && status.reading.raw.hasSensor() && !busy;
    if (accepted)
        ++requestedCalibration;
    if (requestedCalibration != status.calibrationId)
    {
        status.calibrationId = requestedCalibration;
        status.calibration = status.firstStage();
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
    const bool detected = published.reading.raw.hasSensor();
    terms = correctionTerms;
    portEXIT_CRITICAL(&statusLock);
    return detected && micros() - timestamp <= IMU_SAMPLE_TIMEOUT_US;
}

static void publish(const ImuStatus &status, const ImuCorrection &terms)
{
    portENTER_CRITICAL(&statusLock);
    published = status;
    correctionTerms = terms;
    portEXIT_CRITICAL(&statusLock);
}

#endif
