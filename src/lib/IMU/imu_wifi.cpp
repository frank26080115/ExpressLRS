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
        case ImuStatus::Calibration::Sampling:
            obj["calibration"] = "sampling";
            break;
        case ImuStatus::Calibration::Motion:
            obj["calibration"] = "motion";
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

static void writeQuaternion(JsonArray array, const ImuQuaternion &q)
{
    array.add(q.w);
    array.add(q.x);
    array.add(q.y);
    array.add(q.z);
}

#endif
