#include <imu_utils.h>
#include <imu_mixer.h>
#include <unity.h>

void setUp() {}
void tearDown() {}

static void test_mounting_presets()
{
    imu_mixer_t mixer = {};
    mixer.calibration_quaternion[0] = 0.8f;
    mixer.calibration_quaternion[1] = 0.6f;
    const int up[][3] = {
        {0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}
    };
    for (unsigned i = 0; i < 6; ++i)
    {
        mixer.preset_orientation = static_cast<imu_orientation_t>(i + 1);
        ImuReading reading = {};
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            reading.accel_mps2[axis] = up[i][axis] * 9.80665f;
            reading.gyro_dps[axis] = up[i][axis] * 90;
        }
        imu_update_attitude(reading, imu_mounting(mixer), 0);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 90, reading.yaw_rate_dps);
    }
    mixer.preset_orientation = IMU_CUSTOM;
    const ImuQuaternion custom = imu_mounting(mixer);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.8f, custom.w);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.6f, custom.x);
}

static void test_mount_and_yaw()
{
    const float up[][3] = {
        {0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0},
        {0, 0.5f, 0.8660254f}, {0.01f, 0.01f, -0.9999f}, {0.3f, 0.4f, -0.8660254f}
    };
    for (const auto &axis : up)
    {
        ImuReading reading = {};
        for (unsigned i = 0; i < 3; ++i)
            reading.accel_mps2[i] = axis[i] * 9.80665f;

        // A stationary, one-second capture that crosses the micros() wrap.
        ImuStillSamples capture;
        reading.raw.timestamp = 0xfff90000U;
        for (unsigned i = 0; i < 200; ++i)
        {
            TEST_ASSERT_TRUE(capture.add(reading) == ImuStillSamples::Result::Sampling);
            reading.raw.timestamp += 5000;
        }
        TEST_ASSERT_TRUE(capture.add(reading) == ImuStillSamples::Result::Ready);
        const ImuQuaternion mount = capture.mounting();
        imu_update_attitude(reading, mount, 0);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, reading.yaw_deg);

        // A one-second turn around robot up with uneven sampling intervals.
        for (unsigned i = 0; i < 3; ++i)
            reading.gyro_dps[i] = axis[i] * 90;
        for (unsigned i = 0; i < 200; ++i)
            imu_update_attitude(reading, mount, i % 2 ? 4000 : 6000);
        TEST_ASSERT_FLOAT_WITHIN(0.05f, 90, reading.yaw_deg);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 90, reading.yaw_rate_dps);
    }
}

static void test_motion_rejection_and_bias()
{
    ImuReading reading = {};
    ImuStillSamples capture;
    TEST_ASSERT_TRUE(capture.add(reading) == ImuStillSamples::Result::Motion);
    reading.accel_mps2[2] = 9.80665f;
    reading.raw.gyro_dps_per_lsb = 1.0f / 131;
    reading.raw.gyro[2] = 1310;
    capture = {};
    TEST_ASSERT_TRUE(capture.add(reading) == ImuStillSamples::Result::Motion);

    capture = {};
    reading.raw.gyro[2] = -131;
    for (unsigned i = 0; i < 250; ++i)
    {
        TEST_ASSERT_TRUE(capture.add(reading) == ImuStillSamples::Result::Sampling);
        reading.raw.timestamp += 4000;
    }
    TEST_ASSERT_TRUE(capture.add(reading) == ImuStillSamples::Result::Ready);
    float bias[3];
    capture.gyroBias(bias);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -1, bias[2]);
}

static void test_gain_as_fraction_of_stick_error()
{
    imu_mixer_t mixer = {};
    mixer.steering_intention_rate = 10;
    mixer.correction_gain = 1000;
    // 15% stick (123 counts) commands 15 deg/s. At 10 deg/s the 5% shortfall
    // is 41 counts, or 20.5 counts at half gain, rounded away from zero.
    TEST_ASSERT_EQUAL_INT32(41, ImuCorrection::prepare(mixer, -10).calculate(0, 123));
    TEST_ASSERT_EQUAL_INT32(0, ImuCorrection::prepare(mixer, -15).calculate(0, 123));
    TEST_ASSERT_EQUAL_INT32(-41, ImuCorrection::prepare(mixer, -20).calculate(0, 123));
    mixer.correction_gain = 500;
    TEST_ASSERT_EQUAL_INT32(21, ImuCorrection::prepare(mixer, -10).calculate(0, 123));
    TEST_ASSERT_EQUAL_INT32(-21, ImuCorrection::prepare(mixer, 10).calculate(0, -123));
    // A faster robot with the same proportional shortfall needs the same correction.
    mixer.steering_intention_rate = 100;
    TEST_ASSERT_EQUAL_INT32(21, ImuCorrection::prepare(mixer, -100).calculate(0, 123));
    mixer.correction_gain = -500;
    TEST_ASSERT_EQUAL_INT32(-21, ImuCorrection::prepare(mixer, -100).calculate(0, 123));
    mixer.steering_intention_rate = 0;
    TEST_ASSERT_EQUAL_INT32(0, ImuCorrection::prepare(mixer, -100).calculate(0, 123));
}

static void test_steering_correction()
{
    imu_mixer_t mixer = {};
    mixer.correction_gain = 500;
    mixer.steering_intention_rate = 100;
    mixer.movement_intention_start = 50;
    mixer.movement_intention_max = 150;

    // A 10% right turn requests 100 deg/s clockwise. A gyro reading of
    // -80 deg/s leaves 16.4 counts of error, corrected by half at full movement.
    const ImuCorrection turn = ImuCorrection::prepare(mixer, -80);
    TEST_ASSERT_EQUAL_INT32(0, turn.calculate(0, 0));
    TEST_ASSERT_EQUAL_INT32(0, turn.calculate(-25, 25));
    TEST_ASSERT_EQUAL_INT32(4, turn.calculate(-18, 82));
    TEST_ASSERT_EQUAL_INT32(8, turn.calculate(68, 82));
    TEST_ASSERT_EQUAL_INT32(8, turn.calculate(500, 82));
    TEST_ASSERT_EQUAL_INT32(-33, turn.calculate(500, 0));
    TEST_ASSERT_EQUAL_INT32(-12, turn.calculate(500, 41));
    TEST_ASSERT_EQUAL_INT32(49, turn.calculate(500, 164));
    TEST_ASSERT_EQUAL_INT32(-8, ImuCorrection::prepare(mixer, 80).calculate(500, -82));
    TEST_ASSERT_EQUAL_INT32(0, ImuCorrection::prepare(mixer, -100).calculate(500, 82));
    // Driving straight with an unintended left turn calls for right steering.
    TEST_ASSERT_EQUAL_INT32(33, ImuCorrection::prepare(mixer, 80).calculate(500, 0));
}

static void test_ramp_step_and_rounding()
{
    imu_mixer_t mixer = {};
    mixer.correction_gain = 500;
    mixer.steering_intention_rate = 82;
    mixer.movement_intention_start = mixer.movement_intention_max = 10;
    TEST_ASSERT_EQUAL_INT32(0, ImuCorrection::prepare(mixer, 3).calculate(10, 0));
    TEST_ASSERT_EQUAL_INT32(2, ImuCorrection::prepare(mixer, 3).calculate(11, 0));
    TEST_ASSERT_EQUAL_INT32(-2, ImuCorrection::prepare(mixer, -3).calculate(11, 0));
    mixer.movement_intention_max = 0;
    TEST_ASSERT_EQUAL_INT32(2, ImuCorrection::prepare(mixer, 3).calculate(-11, 0));
    mixer.correction_gain = 0;
    TEST_ASSERT_EQUAL_INT32(0, ImuCorrection::prepare(mixer, 250).calculate(-820, 819));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_mounting_presets);
    RUN_TEST(test_mount_and_yaw);
    RUN_TEST(test_motion_rejection_and_bias);
    RUN_TEST(test_gain_as_fraction_of_stick_error);
    RUN_TEST(test_steering_correction);
    RUN_TEST(test_ramp_step_and_rounding);
    return UNITY_END();
}
