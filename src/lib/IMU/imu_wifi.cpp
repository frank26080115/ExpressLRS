#include "imu_wifi.h"

#if defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32)

#include "devImu.h"
#include <ESPAsyncWebServer.h>
#include <AsyncJson.h>

extern bool i2c_enabled;

static void writeQuaternion(JsonArray array, const ImuQuaternion &q)
{
    array.add(q.w);
    array.add(q.x);
    array.add(q.y);
    array.add(q.z);
}

static void handleImu(AsyncWebServerRequest *request)
{
    const String cmd = request->arg("cmd");
    if (cmd != "data" && cmd != "calibrate")
    {
        request->send(400, "text/plain", "Expected cmd=data or cmd=calibrate");
        return;
    }

    ImuStatus status;
    if (!imu_getStatus(status, cmd == "calibrate"))
    {
        request->send(409, "text/plain", status.reading.raw.sensor ? "Calibration already running" : "No IMU detected");
        return;
    }

    auto *response = new AsyncJsonResponse();
    response->addHeader("Cache-Control", "no-store");
    const auto obj = response->getRoot();
    const ImuReading &sample = status.reading;
    obj["i2c_enabled"] = i2c_enabled;
    obj["sensor"] = sample.raw.sensor;
    if (sample.raw.sensor)
    {
        obj["timestamp_us"] = sample.raw.timestamp;
        copyArray(sample.raw.accel, obj["accel_raw"].to<JsonArray>());
        copyArray(sample.raw.gyro, obj["gyro_raw"].to<JsonArray>());
        copyArray(sample.accel_mps2, obj["accel_mps2"].to<JsonArray>());
        copyArray(sample.gyro_dps, obj["gyro_dps"].to<JsonArray>());
        writeQuaternion(obj["quaternion"].to<JsonArray>(), sample.quaternion);
        obj["yaw_deg"] = sample.yaw_deg;
        obj["yaw_rate_dps"] = sample.yaw_rate_dps;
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

void imu_setupServer(AsyncWebServer *srv)
{
    srv->on("/imu", HTTP_GET, handleImu);
}

#endif
