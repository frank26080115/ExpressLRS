// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------

#if defined(TARGET_NATIVE) || (defined(TARGET_RX) && defined(BUILD_SHREW_IMU) && defined(PLATFORM_ESP32))

#include "imu_bosch.h"
#include "imu_utils.h"
#include <string.h>
#if !defined(TARGET_NATIVE)
#include <Arduino.h>
#include <Wire.h>
#endif

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

namespace
{
void setBmiSampleTime(imu_raw_data_t &sample, uint32_t ticks);

namespace sh2
{
constexpr uint8_t ACCEL = 0x01;
constexpr uint8_t CALIBRATED_GYRO = 0x02;
constexpr uint8_t GAME_ROTATION_VECTOR = 0x08;
constexpr uint8_t PRODUCT_ID_RESPONSE = 0xF8;
constexpr uint8_t TIMESTAMP_REBASE = 0xFA;
constexpr uint8_t BASE_TIMESTAMP = 0xFB;
constexpr uint32_t INTERVAL_US = 10000; // 100 Hz for all three reports

#if !defined(TARGET_NATIVE)
constexpr uint8_t EXECUTABLE = 1;
constexpr uint8_t CONTROL = 2;
constexpr uint8_t INPUT_REPORTS = 3;
constexpr uint8_t ME_CALIBRATION = 0x07;
constexpr uint8_t COMMAND_RESPONSE = 0xF1;
constexpr uint8_t COMMAND_REQUEST = 0xF2;
constexpr uint8_t PRODUCT_ID_REQUEST = 0xF9;
constexpr uint8_t SET_FEATURE = 0xFD;

struct Packet
{
    uint8_t channel;
    uint8_t data[256];
    size_t size;
};

bool readPacket(uint8_t address, Packet &packet);
bool sendControl(uint8_t address, uint8_t sequence, const uint8_t *data, size_t size);
#endif
}
}

#if !defined(TARGET_NATIVE)
namespace
{
namespace bmi160
{
constexpr uint8_t PMU_STATUS = 0x03;
constexpr uint8_t GYR_X_LSB = 0x0C;
constexpr uint8_t REG_STATUS = 0x1B;
constexpr uint8_t ACC_CONF = 0x40;
constexpr uint8_t ACC_RANGE = 0x41;
constexpr uint8_t GYR_CONF = 0x42;
constexpr uint8_t GYR_RANGE = 0x43;
constexpr uint8_t CMD = 0x7E;
constexpr uint8_t ACC_NORMAL = 0x11;
constexpr uint8_t GYR_NORMAL = 0x15;
constexpr uint8_t BOTH_READY = 0xC0;
}

namespace bmi270
{
constexpr uint8_t REG_STATUS = 0x03;
constexpr uint8_t BOTH_READY = 0xC0;
constexpr uint8_t ACC_X_LSB = 0x0C;
constexpr uint8_t GYR_CAS = 0x1E;
constexpr uint8_t INTERNAL_STATUS = 0x21;
constexpr uint8_t ACC_CONF = 0x40;
constexpr uint8_t INIT_CTRL = 0x59;
constexpr uint8_t INIT_ADDR = 0x5B;
constexpr uint8_t INIT_DATA = 0x5E;
constexpr uint8_t PWR_CONF = 0x7C;
constexpr uint8_t PWR_CTRL = 0x7D;
constexpr uint8_t CMD = 0x7E;
constexpr uint8_t SOFT_RESET = 0xB6;
}

namespace bmi3
{
constexpr uint8_t ERR_REG = 0x01;
constexpr uint8_t STATUS = 0x02;
constexpr uint8_t ACC_DATA_X = 0x03;
constexpr uint8_t ACC_CONF = 0x20;
constexpr uint8_t GYR_CONF = 0x21;
constexpr uint8_t CMD = 0x7E;
constexpr uint8_t MOTION_READY = 0xC0;
constexpr uint16_t SOFT_RESET = 0xDEAF;
constexpr uint16_t FATAL_OR_CONFIG_ERROR = 0x0061;
}

namespace bno
{
constexpr uint8_t PAGE_ID = 0x07;
constexpr uint8_t ACC_DATA_X_LSB = 0x08;
constexpr uint8_t SYS_STATUS = 0x39;
constexpr uint8_t UNIT_SEL = 0x3B;
constexpr uint8_t OPR_MODE = 0x3D;
constexpr uint8_t PWR_MODE = 0x3E;
constexpr uint8_t IMU_MODE = 0x08;
constexpr uint8_t FUSION_RUNNING = 5;
constexpr uint32_t INTERVAL_US = 10000; // 100 Hz fusion output
}
}

// -----------------------------------------------------------------------------
// Main Flow
// -----------------------------------------------------------------------------

bool BMI160::initialize()
{
    using namespace bmi160;
    if (!writeRegister(CMD, ACC_NORMAL))
    {
        return false;
    }

    // Allow each power-mode command to finish before issuing the next write.
    // The extra tick accounts for starting a delay just before a tick boundary.
    vTaskDelay(pdMS_TO_TICKS(4) + 1);
    if (!writeRegister(CMD, GYR_NORMAL))
    {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(80) + 1);

    uint8_t power;
    return readRegister(PMU_STATUS, &power, 1) && (power & 0x3C) == 0x14 &&
           writeRegister(ACC_CONF, 0x29) && // 200 Hz, normal bandwidth
           writeRegister(ACC_RANGE, 0x03) && // +/-2 g
           writeRegister(GYR_CONF, 0x29) && // 200 Hz, normal bandwidth
           writeRegister(GYR_RANGE, 0x02);   // +/-500 degrees/s
}

ImuBase::PollResult BMI160::poll(imu_raw_data_t &sample)
{
    using namespace bmi160;
    uint8_t status;
    if (!readRegister(REG_STATUS, &status, 1))
    {
        return PollResult::Error;
    }
    if ((status & BOTH_READY) != BOTH_READY)
    {
        return PollResult::Waiting;
    }

    // Read the six axes and their latched SENSORTIME in the same burst.
    uint8_t data[15];
    if (!readRegister(GYR_X_LSB, data, sizeof(data)))
    {
        return PollResult::Error;
    }

    sample.timestamp = micros();
    sample.sensor = ImuSensor::BMI160;
    setBmiSampleTime(sample, imu_readU24LE(data + 12));
    sample.hasGyroBias = false;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.gyro[axis] = imu_readI16LE(&data[axis * 2]);
        sample.accel[axis] = imu_readI16LE(&data[6 + axis * 2]);
    }
    return PollResult::Sample;
}

bool BMI270::initialize()
{
    using namespace bmi270;
    // The configuration can only be loaded once per reset, including on retries.
    if (!writeRegister(CMD, SOFT_RESET))
        return false;
    vTaskDelay(pdMS_TO_TICKS(2) + 1);
    if (!writeRegister(PWR_CONF, 0x02)) // Disable advanced power saving.
        return false;
    vTaskDelay(pdMS_TO_TICKS(1) + 1); // At least 450 us before the next write.

    if (!uploadConfiguration())
        return false;
    vTaskDelay(pdMS_TO_TICKS(20) + 1);
    uint8_t status;
    if (!readRegister(INTERNAL_STATUS, &status, 1) || (status & 0x0F) != 0x01)
        return false;

    // Maximum FIFO exposes the factory gyro cross-axis coefficient at 0x1E.
    // Write ACC_CONF through GYR_RANGE together. Both run at 200 Hz with
    // normal bandwidth, +/-2 g, +/-500 deg/s and high-performance gyro noise filtering.
    const uint8_t settings[] = {0xA9, 0x00, 0xE9, 0x02};
    if (!readRegister(GYR_CAS, &gyroCas, 1) ||
        !writeRegister(ACC_CONF, settings, sizeof(settings)) ||
        !writeRegister(PWR_CTRL, 0x0E)) // Temperature, gyro and accelerometer
        return false;
    vTaskDelay(pdMS_TO_TICKS(50) + 1); // Allow gyro startup before polling.
    return readRegister(PWR_CTRL, &status, 1) && (status & 0x0E) == 0x0E;
}

ImuBase::PollResult BMI270::poll(imu_raw_data_t &sample)
{
    using namespace bmi270;
    uint8_t status;
    if (!readRegister(REG_STATUS, &status, 1))
        return PollResult::Error;
    if ((status & BOTH_READY) != BOTH_READY)
        return PollResult::Waiting;

    // The data burst clears both ready flags. Acceleration comes first on BMI270.
    uint8_t data[15]; // Six axes followed by SENSORTIME at 0x18.
    if (!readRegister(ACC_X_LSB, data, sizeof(data)) ||
        !decodeSample(data, sizeof(data), gyroCas, sample))
        return PollResult::Error;
    sample.timestamp = micros();
    return PollResult::Sample;
}

bool BMI3xx::initialize()
{
    using namespace bmi3;
    ready = 0;
    if (!writeWord(CMD, SOFT_RESET))
        return false;
    vTaskDelay(pdMS_TO_TICKS(10) + 1);

    // High performance, 200 Hz and ODR/4 bandwidth for both sensors.
    if (!writeWord(ACC_CONF, 0x7089) || !writeWord(GYR_CONF, 0x70A9))
        return false;

    vTaskDelay(pdMS_TO_TICKS(50) + 1);
    uint16_t errors;
    return readWord(ERR_REG, errors) && !(errors & FATAL_OR_CONFIG_ERROR);
}

ImuBase::PollResult BMI3xx::poll(imu_raw_data_t &sample)
{
    using namespace bmi3;
    uint16_t status;
    if (!readWord(bmi3::STATUS, status))
    {
        ready = 0;
        return PollResult::Error;
    }

    // STATUS clears on read, so the two ready flags can arrive on separate polls.
    ready |= status & MOTION_READY;
    if (ready != MOTION_READY)
        return PollResult::Waiting;
    ready = 0;

    uint8_t data[20]; // Two dummy bytes, six axes, temperature and SENSOR_TIME_0/1.
    if (!readRegister(ACC_DATA_X, data, sizeof(data)) ||
        !decodeSample(m_sensor, data, sizeof(data), sample))
        return PollResult::Error;

    sample.timestamp = micros();
    return PollResult::Sample;
}

bool BNO055::initialize()
{
    using namespace bno;
    // Enter CONFIGMODE before changing units or power, including on retries.
    if (!writeRegister(PAGE_ID, 0) || !writeRegister(OPR_MODE, 0))
        return false;
    vTaskDelay(pdMS_TO_TICKS(20) + 1);
    if (!writeRegister(PWR_MODE, 0)) // Normal power
        return false;
    vTaskDelay(pdMS_TO_TICKS(10) + 1);

    // Android orientation, m/s^2 and deg/s. IMU mode ignores the magnetometer.
    if (!writeRegister(UNIT_SEL, 0x80) || !writeRegister(OPR_MODE, IMU_MODE))
        return false;
    vTaskDelay(pdMS_TO_TICKS(10) + 1);
    lastReadUs = micros();
    return true;
}

ImuBase::PollResult BNO055::poll(imu_raw_data_t &sample)
{
    using namespace bno;
    // The fusion output has no per-sample data-ready flag.
    const uint32_t now = micros();
    if (now - lastReadUs < INTERVAL_US)
        return PollResult::Waiting;
    lastReadUs = now;

    uint8_t status;
    if (!readRegister(SYS_STATUS, &status, 1))
        return PollResult::Error;
    if (status != FUSION_RUNNING)
        return PollResult::Waiting;

    uint8_t data[32]; // 0x08 through 0x27, including the entire quaternion.
    if (!readRegister(ACC_DATA_X_LSB, data, sizeof(data)))
        return PollResult::Error;
    if (!decodeSample(data, sizeof(data), sample))
        return PollResult::Waiting;
    sample.timestamp = micros();
    return PollResult::Sample;
}

ImuSensor BNO08x::identify(uint8_t address)
{
    using namespace sh2;
    // WARNING: this probe writes an SH-2 request before identity is known.
    // Sharing 0x4A or 0x4B with any other peripheral is dangerous because
    // it may interpret those bytes as configuration writes on every probe.
    Wire.beginTransmission(address);
    // This address probe blocks the IMU thread. Only send a request if the device ACKs.
    if (Wire.endTransmission() != 0)
        return ImuSensor::Undetected;

    // Request before polling because an idle BNO085 stretches SCL until it has data.
    const uint8_t request[] = {PRODUCT_ID_REQUEST, 0};
    if (!sendControl(address, 0, request, sizeof(request)))
        return ImuSensor::Undetected;

    // Boot advertisements and several software components can precede the application ID.
    const uint32_t startUs = micros();
    while (micros() - startUs < 100000)
    {
        Packet packet;
        if (!readPacket(address, packet))
            break;
        if (packet.channel == CONTROL)
        {
            const ImuSensor sensor = sensorFromProductId(packet.data, packet.size);
            if (sensor != ImuSensor::Undetected)
                return sensor;
        }
        vTaskDelay(1);
    }
    return ImuSensor::Undetected;
}

bool BNO08x::initialize()
{
    using namespace sh2;
    reports = {};
    // Enable dynamic accelerometer and gyro calibration. Keep the magnetometer
    // out of both calibration and fusion around motors and high-current wiring.
    const uint8_t calibration[12] = {COMMAND_REQUEST, commandSequence++, ME_CALIBRATION, 1, 1};
    if (!sendControl(address(), controlSequence++, calibration, sizeof(calibration)))
        return false;

    // Wait for the acknowledgement so queued samples from before a retry cannot
    // be mistaken for new data. Each initialization restores volatile settings.
    const uint32_t startUs = micros();
    while (true)
    {
        Packet packet;
        if (micros() - startUs >= 100000 || !readPacket(address(), packet))
            return false;
        if (packet.channel == CONTROL && packet.size >= 6 && packet.data[0] == COMMAND_RESPONSE &&
            packet.data[2] == ME_CALIBRATION && packet.data[3] == calibration[1])
        {
            if (packet.data[5] != 0)
                return false;
            break;
        }
        vTaskDelay(1);
    }

    const uint8_t features[] = {ACCEL, CALIBRATED_GYRO, GAME_ROTATION_VECTOR};
    for (uint8_t feature : features)
    {
        // Set Feature uses a little-endian report interval and zero batch delay.
        const uint8_t request[17] = {SET_FEATURE, feature, 0, 0, 0, uint8_t(INTERVAL_US),
                                     uint8_t(INTERVAL_US >> 8), uint8_t(INTERVAL_US >> 16), uint8_t(INTERVAL_US >> 24)};
        if (!sendControl(address(), controlSequence++, request, sizeof(request)))
            return false;
    }
    nextPollUs = micros() + INTERVAL_US;
    return true;
}

ImuBase::PollResult BNO08x::poll(imu_raw_data_t &sample)
{
    using namespace sh2;
    // Without a dedicated interrupt pin an early read can hold SCL low on
    // BNO085. Leave time for the next sample while allowing split packets
    // to be collected on successive worker ticks.
    if (int32_t(micros() - nextPollUs) < 0)
        return PollResult::Waiting;
    Packet packet;
    if (!readPacket(address(), packet))
    {
        reports = {}; // Never complete a partial set across a failed transaction.
        return PollResult::Error;
    }
    if (packet.channel == EXECUTABLE && packet.size && packet.data[0] == 1)
    {
        // Reset complete. The worker will re-enable all reports on this same part.
        reports = {};
        controlSequence = commandSequence = 0;
        return PollResult::Error;
    }
    if (packet.channel == INPUT_REPORTS && reports.append(packet.data, packet.size, m_sensor, micros(), sample))
    {
        nextPollUs = sample.timestamp + INTERVAL_US / 2;
        return PollResult::Sample;
    }
    return PollResult::Waiting;
}

#endif

// -----------------------------------------------------------------------------
// Supporting Functions
// -----------------------------------------------------------------------------

ImuSensor BNO08x::sensorFromProductId(const uint8_t *data, size_t size)
{
    // SH-2 identifies firmware components. Only recognize known application
    // part numbers, since bootloader IDs can be shared between models.
    while (size >= 16 && data[0] == sh2::PRODUCT_ID_RESPONSE)
    {
        switch (imu_readU32LE(data + 4))
        {
        case 10004148: return ImuSensor::BNO085;
        case 10004563: return ImuSensor::BNO086;
        }
        data += 16;
        size -= 16;
    }
    return ImuSensor::Undetected;
}

bool BNO08xReports::append(const uint8_t *data, size_t size, ImuSensor sensor, uint32_t nowUs, imu_raw_data_t &sample)
{
    using namespace sh2;
    constexpr uint8_t accelReady = 1, gyroReady = 2, attitudeReady = 4;
    if (nowUs - pending.timestamp > 3 * INTERVAL_US)
        ready = 0;
    if (!ready)
        pending.timestamp = nowUs;

    while (size)
    {
        const uint8_t id = data[0];
        size_t length = 0;
        switch (id)
        {
        // SH-2 timestamps describe fusion time. The chip already integrated
        // the gyro, so skip these records. Resolve the stale-batch ambiguity
        // by timing I2C health locally when the complete set arrives.
        case BASE_TIMESTAMP:
        case TIMESTAMP_REBASE:     length = 5; break;
        case ACCEL:
        case CALIBRATED_GYRO:      length = 10; break;
        case GAME_ROTATION_VECTOR: length = 12; break;
        }
        if (!length || size < length)
        {
            ready = 0;
            return false;
        }

        if (id == ACCEL || id == CALIBRATED_GYRO)
        {
            int16_t *axes = id == ACCEL ? pending.accel : pending.gyro;
            for (unsigned axis = 0; axis < 3; ++axis)
                axes[axis] = imu_readI16LE(data + 4 + 2 * axis);
            ready |= id == ACCEL ? accelReady : gyroReady;
        }
        else if (id == GAME_ROTATION_VECTOR)
        {
            // SH-2 transmits Q14 i, j, k, real. The mixer expects scalar first.
            constexpr float scale = 1.0f / 16384.0f;
            const ImuQuaternion q = {imu_readI16LE(data + 10) * scale, imu_readI16LE(data + 4) * scale,
                                     imu_readI16LE(data + 6) * scale, imu_readI16LE(data + 8) * scale};
            const float norm2 = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
            if (norm2 < 0.98f || norm2 > 1.02f)
            {
                ready = 0;
                return false;
            }
            pending.attitude = q.normalized();
            ready |= attitudeReady;
        }
        data += length;
        size -= length;
    }
    if (ready != (accelReady | gyroReady | attitudeReady))
        return false;

    ready = 0;
    pending.sensor = sensor;
    pending.timestamp = nowUs;
    pending.hasGyroBias = true; // SH-2 already removed the bias. Leave gyro_bias_dps at zero.
    sample = pending;
    return true;
}

bool BNO055::decodeSample(const uint8_t *data, size_t size, imu_raw_data_t &sample)
{
    if (size != 32)
        return false;

    // Q14, scalar first. Reject uninitialized or corrupt fusion data.
    constexpr float scale = 1.0f / 16384.0f;
    const ImuQuaternion q = {imu_readI16LE(data + 24) * scale, imu_readI16LE(data + 26) * scale,
                             imu_readI16LE(data + 28) * scale, imu_readI16LE(data + 30) * scale};
    const float norm2 = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
    if (norm2 < 0.98f || norm2 > 1.02f)
        return false;

    sample.sensor = ImuSensor::BNO055;
    sample.attitude = q.normalized();
    // Fusion mode reports offset-compensated rates. Suppress software zeroing
    // and leave no additional bias for gyroDps() to subtract.
    sample.hasGyroBias = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.accel[axis] = imu_readI16LE(data + 2 * axis);
        sample.gyro[axis] = imu_readI16LE(data + 12 + 2 * axis);
        sample.gyro_bias_dps[axis] = 0;
    }
    return true;
}

namespace
{
void setBmiSampleTime(imu_raw_data_t &sample, uint32_t ticks)
{
    // At the configured 200 Hz, bit 7 of the 25.6 kHz sensor clock toggles
    // once per sample. Drop the intra-sample read phase. The low 16 sample
    // bits wrap identically for the 24-bit and 32-bit Bosch counters.
    sample.sensorTime = uint16_t(ticks >> 7);
    sample.sensorTickUs = 5000;
}
}

bool BMI270::decodeSample(const uint8_t *data, size_t size, uint8_t gyroCas, imu_raw_data_t &sample)
{
    if (size != 15)
        return false;
    sample.sensor = ImuSensor::BMI270;
    setBmiSampleTime(sample, imu_readU24LE(data + 12));
    sample.hasGyroBias = false;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.accel[axis] = imu_readI16LE(data + 2 * axis);
        sample.gyro[axis] = imu_readI16LE(data + 6 + 2 * axis);
    }

    // Bosch specifies a signed 7-bit coefficient in units of 1/512.
    // Remove the Z contribution from X and saturate at the ADC limits.
    const int32_t factor = (gyroCas & 0x3F) - (gyroCas & 0x40);
    const int32_t x = sample.gyro[0] - factor * sample.gyro[2] / 512;
    sample.gyro[0] = x > INT16_MAX ? INT16_MAX : x < INT16_MIN ? INT16_MIN : int16_t(x);
    return true;
}

bool BMI3xx::decodeSample(ImuSensor sensor, const uint8_t *data, size_t size, imu_raw_data_t &sample)
{
    if (size != 20 || (sensor != ImuSensor::BMI323 && sensor != ImuSensor::BMI330))
        return false;
    sample.sensor = sensor;
    setBmiSampleTime(sample, imu_readU32LE(data + 16));
    sample.hasGyroBias = false;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.accel[axis] = imu_readI16LE(data + 2 + 2 * axis);
        sample.gyro[axis] = imu_readI16LE(data + 8 + 2 * axis);
    }
    return true;
}

#if !defined(TARGET_NATIVE)
// -----------------------------------------------------------------------------
// Small Helpers
// -----------------------------------------------------------------------------

namespace
{
namespace sh2
{
bool readPacket(uint8_t address, Packet &packet)
{
    // SHTP uses separate I2C reads. Every partial read starts with another
    // four-byte header giving the length of the remaining cargo plus header.
    uint8_t buffer[64];
    constexpr size_t header = 4;
    if (Wire.requestFrom(address, header, true) != header || Wire.readBytes(buffer, header) != header)
        return false;
    const uint16_t length = imu_readU16LE(buffer);
    packet.channel = buffer[2];
    packet.size = 0;
    if (!length)
        return true; // An idle BNO086 replies with a zero-length packet.

    const size_t total = length & 0x7FFF;
    if (total < header || total > 1024 || packet.channel > 5)
        return false;
    size_t remaining = total - header;
    // Drain large boot advertisements and orphaned continuations after an
    // interrupted transfer without decoding a partial report as a new one.
    const bool keep = !(length & 0x8000) && remaining <= sizeof(packet.data);
    while (remaining)
    {
        const size_t count = remaining + header < sizeof(buffer) ? remaining + header : sizeof(buffer);
        if (Wire.requestFrom(address, count, true) != count || Wire.readBytes(buffer, count) != count ||
            buffer[2] != packet.channel || (imu_readU16LE(buffer) & 0x7FFF) != remaining + header)
            return false;
        if (keep)
        {
            memcpy(packet.data + packet.size, buffer + header, count - header);
            packet.size += count - header;
        }
        remaining -= count - header;
    }
    return true;
}

bool sendControl(uint8_t address, uint8_t sequence, const uint8_t *data, size_t size)
{
    const uint8_t header[] = {uint8_t(size + 4), 0, CONTROL, sequence};
    Wire.beginTransmission(address);
    size_t written = Wire.write(header, sizeof(header));
    written += Wire.write(data, size);
    // endTransmission blocks until the SHTP packet is sent or fails on the IMU thread.
    return Wire.endTransmission() == 0 && written == sizeof(header) + size;
}
}
}

// Bosch Sensortec BMI270 SensorAPI v2.86.1, maximum FIFO configuration.
// https://github.com/boschsensortec/BMI270_SensorAPI/blob/d270cdee303b2ed9ea4c43fb7064da8ded8a48b4/bmi270_maximum_fifo.c
// The following license applies to the configuration bytes.
/**
* Copyright (c) 2023 Bosch Sensortec GmbH. All rights reserved.
*
* BSD-3-Clause
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:
*
* 1. Redistributions of source code must retain the above copyright
*    notice, this list of conditions and the following disclaimer.
*
* 2. Redistributions in binary form must reproduce the above copyright
*    notice, this list of conditions and the following disclaimer in the
*    documentation and/or other materials provided with the distribution.
*
* 3. Neither the name of the copyright holder nor the names of its
*    contributors may be used to endorse or promote products derived from
*    this software without specific prior written permission.
*
* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
* "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
* LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
* FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
* COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
* INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
* (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
* SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
* HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
* STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
* IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
* POSSIBILITY OF SUCH DAMAGE.
*/
static constexpr uint8_t bmi270Config[] = {
    0xc8, 0x2e, 0x00, 0x2e, 0x80, 0x2e, 0x1a, 0x00, 0xc8, 0x2e, 0x00, 0x2e, 0xc8, 0x2e, 0x00, 0x2e,
    0xc8, 0x2e, 0x00, 0x2e, 0xc8, 0x2e, 0x00, 0x2e, 0xc8, 0x2e, 0x00, 0x2e, 0xc8, 0x2e, 0x00, 0x2e,
    0x90, 0x32, 0x21, 0x2e, 0x59, 0xf5, 0x10, 0x30, 0x21, 0x2e, 0x6a, 0xf5, 0x1a, 0x24, 0x22, 0x00,
    0x80, 0x2e, 0x3b, 0x00, 0xc8, 0x2e, 0x44, 0x47, 0x22, 0x00, 0x37, 0x00, 0xa4, 0x00, 0xff, 0x0f,
    0xd1, 0x00, 0x07, 0xad, 0x80, 0x2e, 0x00, 0xc1, 0x80, 0x2e, 0x00, 0xc1, 0x80, 0x2e, 0x00, 0xc1,
    0x80, 0x2e, 0x00, 0xc1, 0x80, 0x2e, 0x00, 0xc1, 0x80, 0x2e, 0x00, 0xc1, 0x80, 0x2e, 0x00, 0xc1,
    0x80, 0x2e, 0x00, 0xc1, 0x80, 0x2e, 0x00, 0xc1, 0x80, 0x2e, 0x00, 0xc1, 0x80, 0x2e, 0x00, 0xc1,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x11, 0x24, 0xfc, 0xf5, 0x80, 0x30, 0x40, 0x42, 0x50, 0x50,
    0x00, 0x30, 0x12, 0x24, 0xeb, 0x00, 0x03, 0x30, 0x00, 0x2e, 0xc1, 0x86, 0x5a, 0x0e, 0xfb, 0x2f,
    0x21, 0x2e, 0xfc, 0xf5, 0x13, 0x24, 0x63, 0xf5, 0xe0, 0x3c, 0x48, 0x00, 0x22, 0x30, 0xf7, 0x80,
    0xc2, 0x42, 0xe1, 0x7f, 0x3a, 0x25, 0xfc, 0x86, 0xf0, 0x7f, 0x41, 0x33, 0x98, 0x2e, 0xc2, 0xc4,
    0xd6, 0x6f, 0xf1, 0x30, 0xf1, 0x08, 0xc4, 0x6f, 0x11, 0x24, 0xff, 0x03, 0x12, 0x24, 0x00, 0xfc,
    0x61, 0x09, 0xa2, 0x08, 0x36, 0xbe, 0x2a, 0xb9, 0x13, 0x24, 0x38, 0x00, 0x64, 0xbb, 0xd1, 0xbe,
    0x94, 0x0a, 0x71, 0x08, 0xd5, 0x42, 0x21, 0xbd, 0x91, 0xbc, 0xd2, 0x42, 0xc1, 0x42, 0x00, 0xb2,
    0xfe, 0x82, 0x05, 0x2f, 0x50, 0x30, 0x21, 0x2e, 0x21, 0xf2, 0x00, 0x2e, 0x00, 0x2e, 0xd0, 0x2e,
    0xf0, 0x6f, 0x02, 0x30, 0x02, 0x42, 0x20, 0x26, 0xe0, 0x6f, 0x02, 0x31, 0x03, 0x40, 0x9a, 0x0a,
    0x02, 0x42, 0xf0, 0x37, 0x05, 0x2e, 0x5e, 0xf7, 0x10, 0x08, 0x12, 0x24, 0x1e, 0xf2, 0x80, 0x42,
    0x83, 0x84, 0xf1, 0x7f, 0x0a, 0x25, 0x13, 0x30, 0x83, 0x42, 0x3b, 0x82, 0xf0, 0x6f, 0x00, 0x2e,
    0x00, 0x2e, 0xd0, 0x2e, 0x12, 0x40, 0x52, 0x42, 0x00, 0x2e, 0x12, 0x40, 0x52, 0x42, 0x3e, 0x84,
    0x00, 0x40, 0x40, 0x42, 0x7e, 0x82, 0xe1, 0x7f, 0xf2, 0x7f, 0x98, 0x2e, 0x6a, 0xd6, 0x21, 0x30,
    0x23, 0x2e, 0x61, 0xf5, 0xeb, 0x2c, 0xe1, 0x6f,
};
static_assert(sizeof(bmi270Config) == 328, "Incomplete BMI270 maximum FIFO configuration");

bool BMI270::uploadConfiguration() const
{
    using namespace bmi270;
    if (!writeRegister(INIT_CTRL, 0))
        return false;

    // INIT_ADDR counts 16-bit words, split across a low nibble and a high byte.
    // Keep each burst within the Wire buffer including the register address.
    constexpr size_t chunk = 16;
    for (size_t offset = 0; offset < sizeof(bmi270Config); offset += chunk)
    {
        const size_t word = offset / 2;
        const uint8_t addressBytes[] = {uint8_t(word & 0x0F), uint8_t(word >> 4)};
        const size_t remaining = sizeof(bmi270Config) - offset;
        if (!writeRegister(INIT_ADDR, addressBytes, sizeof(addressBytes)) ||
            !writeRegister(INIT_DATA, bmi270Config + offset, remaining < chunk ? remaining : chunk))
            return false;
    }
    return writeRegister(INIT_CTRL, 1);
}

bool BMI3xx::readWord(uint8_t reg, uint16_t &value) const
{
    uint8_t data[4];
    if (!readRegister(reg, data, sizeof(data)))
        return false;
    value = imu_readU16LE(data + 2); // Every I2C read starts with two dummy bytes.
    return true;
}

bool BMI3xx::writeWord(uint8_t reg, uint16_t value) const
{
    const uint8_t data[] = {uint8_t(value), uint8_t(value >> 8)};
    return writeRegister(reg, data, sizeof(data));
}
#endif

#endif
