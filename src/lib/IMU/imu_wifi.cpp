// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#include "imu_wifi.h"

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "devImu.h"
#include <ESPAsyncWebServer.h>
#include <AsyncJson.h>

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------

static void handleImu(AsyncWebServerRequest *request);
static const char *sensorName(ImuSensor sensor);
static void writeQuaternion(JsonArray array, const ImuQuaternion &q);

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

void imu_setupServer(AsyncWebServer *srv)
{
    srv->on("/imu", HTTP_GET, handleImu);
}

static void handleImu(AsyncWebServerRequest *request)
{
    // GET /imu accepts cmd=data for status only or cmd=calibrate to start mounting calibration and return status.
    const String cmd = request->arg("cmd");
    if (cmd != "data" && cmd != "calibrate")
    {
        request->send(400, "text/plain", "Expected cmd=data or cmd=calibrate");
        return;
    }

    ImuStatus status;
    // Passing startCalibration=true also queues calibration on the IMU worker if the sensor is available and idle.
    if (!imu_getStatus(status, cmd == "calibrate"))
    {
        request->send(409, "text/plain", status.reading.raw.hasSensor() ? "Calibration already running" : "No IMU detected");
        return;
    }

    auto *response = new AsyncJsonResponse();
    response->addHeader("Cache-Control", "no-store");
    const auto obj = response->getRoot();
    const ImuReading &sample = status.reading;
    if (const char *name = sensorName(status.detectedSensor))
        obj["sensor"] = name;
    if (status.error)
        obj["error"] = true;
    if (sample.raw.hasSensor())
    {
        writeQuaternion(obj["quaternion"].to<JsonArray>(), sample.quaternion);
        obj["calibration_id"] = status.calibrationId;
        switch (status.calibration)
        {
        case ImuStatus::Calibration::Idle:
            obj["calibration"] = "idle";
            break;
        case ImuStatus::Calibration::Zeroing:
            obj["calibration"] = "zeroing";
            break;
        case ImuStatus::Calibration::Sampling:
            obj["calibration"] = "sampling";
            break;
        case ImuStatus::Calibration::Motion:
            obj["calibration"] = "motion";
            if (status.failedGravity >= 0)
            {
                char reason[96];
                snprintf(reason, sizeof(reason), "Measured gravity %.2f m/s². Expected 8.34 to 11.28 m/s².", status.failedGravity);
                obj["reason"] = String(reason);
            }
            else
                obj["reason"] = status.calibrationFailure;
            break;
        case ImuStatus::Calibration::Ready:
            obj["calibration"] = "ready";
            writeQuaternion(obj["mount_quaternion"].to<JsonArray>(), status.mounting);
            break;
        }
    }
    response->setLength();
    request->send(response);
}

// -----------------------------------------------------------------------------
// Small Helpers
// -----------------------------------------------------------------------------

static const char *sensorName(ImuSensor sensor)
{
    switch (sensor)
    {
    case ImuSensor::Undetected: return nullptr;
    case ImuSensor::MPU6050: return "MPU-6050";
    case ImuSensor::MPU6500: return "MPU-6500";
    case ImuSensor::ICM20948: return "ICM-20948";
    case ImuSensor::ICM20689: return "ICM-20689";
    case ImuSensor::ICM42688P: return "ICM-42688-P";
    case ImuSensor::LSM6DSV16X: return "LSM6DSV16X";
    case ImuSensor::LSM6DSO: return "LSM6DSO";
    case ImuSensor::LSM9DS1: return "LSM9DS1";
    case ImuSensor::ISM330DHCX: return "ISM330DHCX";
    case ImuSensor::BMI160: return "BMI160";
    case ImuSensor::BMI270: return "BMI270";
    case ImuSensor::BMI323: return "BMI323";
    case ImuSensor::BMI330: return "BMI330";
    case ImuSensor::BNO055: return "BNO055";
    case ImuSensor::BNO085: return "BNO085";
    case ImuSensor::BNO086: return "BNO086";
    }
    return nullptr;
}

static void writeQuaternion(JsonArray array, const ImuQuaternion &q)
{
    array.add(q.w);
    array.add(q.x);
    array.add(q.y);
    array.add(q.z);
}

#endif
