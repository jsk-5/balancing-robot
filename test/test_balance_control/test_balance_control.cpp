#include <BalanceController.h>
#include <StartupArming.h>
#include <assert.h>
#include <initializer_list>
#include <stdio.h>

using namespace balance;

void near(float actual, float expected, float tolerance = 0.01f)
{
    if (fabsf(actual - expected) > tolerance)
    {
        fprintf(stderr, "Expected %.6f, got %.6f (tolerance %.6f)\n", expected, actual, tolerance);
        assert(false);
    }
}

void testStationaryAndVibration()
{
    AttitudeFilter filter;
    filter.reset({0, 0, 1});
    for (int index = 0; index < 2000; index++)
    {
        // Alternating accelerometer vibration must not become a large tilt command.
        filter.update({index % 2 == 0 ? 0.12f : -0.12f, 0, 1}, {}, 0.005f);
        assert(fabsf(filter.tiltDeg) < 0.1f);
        assert(filter.gravity.finite());
        near(filter.gravity.norm(), 1);
    }
}

void testGyroRotationAndUpsideDownMount()
{
    for (float zSign : {1.0f, -1.0f})
    {
        AttitudeFilter filter;
        filter.reset({0, 0, zSign});
        filter.rateCutoffHz = 80;
        // Acceleration trust is zero during this synthetic translation. Gyro Y
        // alone must predict positive X tilt for either mounting orientation.
        for (int index = 0; index < 200; index++)
        {
            filter.update({0, 0, 1.5f * zSign}, {0, -20 * zSign, 0}, 0.005f);
        }
        near(filter.tiltDeg, 20, 0.1f);
        near(filter.tiltRateDps, 20, 0.02f);
        near(filter.accelTrust, 0);
    }
    AttitudeFilter filter;
    filter.reset({0, 0, 1});
    for (int index = 0; index < 100; index++) filter.update({0, 0, 1.5f}, {30, 0, 0}, 0.005f);
    assert(filter.gravity.y > 0.24f); // Gyro X also participates in gravity prediction.
    float previousX = filter.gravity.x;
    for (int index = 0; index < 100; index++) filter.update({0, 0, 1.5f}, {0, 0, 30}, 0.005f);
    assert(filter.gravity.x > previousX + 0.05f); // Cross-axis effect from gyro Z.
}

void testAccelerometerCorrection()
{
    AttitudeFilter filter;
    filter.reset({0, 0, -1});
    float angle = 10 * DEG_TO_RAD_F;
    for (int index = 0; index < 1000; index++)
    {
        filter.update({sinf(angle), 0, -cosf(angle)}, {}, 0.005f);
    }
    near(filter.tiltDeg, 10, 0.02f);
    near(filter.accelTiltDeg, 10, 0.02f);
    near(filter.accelTrust, 1);
}

void testMagneticRejectionAndHeadingIsolation()
{
    AttitudeFilter filter;
    filter.reset({0.1f, 0.05f, -0.99f});
    Vector3 initialGravity = filter.gravity;
    assert(!filter.updateMagneticHeading({}, 0.01f));
    assert(!filter.headingValid);
    assert(filter.updateMagneticHeading({30, 0, 20}, 0.01f));
    assert(filter.headingValid);
    float previousHeading = filter.headingDeg;
    assert(!filter.updateMagneticHeading({300, -200, 100}, 0.01f));
    near(filter.headingDeg, previousHeading);
    // Same field strength but a very different direction must still not change tilt.
    for (int index = 0; index < 200; index++) filter.updateMagneticHeading({0, 30, 20}, 0.01f);
    near(filter.gravity.x, initialGravity.x);
    near(filter.gravity.y, initialGravity.y);
    near(filter.gravity.z, initialGravity.z);
    assert(fabsf(wrapDegrees(filter.headingDeg - previousHeading)) > 10);
}

void testPidTermsAndNoTargetDerivativeKick()
{
    PidController pid;
    pid.targetDeg = 0; // Test arithmetic against an explicit zero reference.
    pid.kp = 100;
    pid.ki = 10;
    pid.kd = 4;
    pid.maxAccelerationStepsS2 = 200000;
    float output = pid.update(2, 3, 0.01f);
    near(pid.pTerm, 200);
    near(pid.iTerm, 0.2f);
    near(pid.dTerm, 12);
    near(output, 2.122f);
    pid.targetDeg = 1;
    pid.update(2, 3, 0.01f);
    near(pid.dTerm, 12); // Target changes do not create a derivative impulse.
    pid.reset();
    near(pid.outputStepsS, 0);
    near(pid.iTerm, 0);
    pid.ki = 0;
    pid.iTerm = 100;
    pid.update(0, 0, 0.01f);
    near(pid.iTerm, 0);
}

void testInvalidPidInputs()
{
    for (float invalid : {NAN, INFINITY, -INFINITY})
    {
        PidController pid;
        assert(!isfinite(pid.update(invalid, 0, 0.005f)));
        assert(!isfinite(pid.update(0, invalid, 0.005f)));
        assert(!isfinite(pid.update(0, 0, invalid)));
        assert(!isfinite(pid.update(0, 0, 0.005f, invalid)));
        pid.targetDeg = invalid;
        assert(!isfinite(pid.update(0, 0, 0.005f)));
        assert(pid.outputStepsS == 0); // Invalid inputs never become a bounded speed.
    }
    PidController pid;
    assert(!isfinite(pid.update(0, 0, 0)));
    assert(!isfinite(pid.update(0, 0, -0.005f)));
}

void testInvalidFallInputs()
{
    for (float invalid : {NAN, INFINITY, -INFINITY})
    {
        for (bool invalidGravity : {false, true})
        {
            FallProtection protection;
            Vector3 gravity = invalidGravity ? Vector3{invalid, 0, 1} : Vector3{0, 0, 1};
            Vector3 acceleration = invalidGravity ? Vector3{0, 0, 1} : Vector3{invalid, 0, 1};
            assert(!protection.uprightForArming(gravity, acceleration, 1, 0, 5));
            assert(protection.update(gravity, acceleration, 1, 0));
        }
    }
}

void testSaturationSlewAndAntiWindup()
{
    PidController pid;
    pid.targetDeg = 0;
    pid.kp = 100;
    pid.ki = 100;
    pid.kd = 0;
    pid.maxRateStepsS = 100;
    pid.maxAccelerationStepsS2 = 1000;
    near(pid.update(20, 0, 0.005f), 5);
    assert(pid.accelerationLimited);
    for (int index = 0; index < 1000; index++) pid.update(20, 0, 0.005f);
    near(pid.outputStepsS, 100);
    assert(pid.saturated);
    near(pid.iTerm, 0); // No accumulated windup after prolonged saturation.
    float previous = pid.outputStepsS;
    for (int index = 0; index < 100; index++)
    {
        float output = pid.update(-20, 0, 0.005f);
        assert(fabsf(output - previous) <= 5.001f);
        assert(fabsf(output) <= 100);
        previous = output;
    }
    near(pid.outputStepsS, -100);
    pid.reset();
    pid.kp = 0;
    pid.maxAccelerationStepsS2 = 1000;
    pid.maxRateStepsS = 1000000;
    for (int index = 0; index < 2000; index++) pid.update(1, 0, 0.005f);
    near(pid.iTerm, 300); // I contribution is bounded to 30% of the acceleration limit.
    pid.update(-1, 0, 0.005f);
    assert(pid.iTerm < 300);
    pid.maxAccelerationStepsS2 = 100;
    pid.update(20, 0, 0.005f);
    assert(fabsf(pid.iTerm) <= 30.001f); // A live acceleration-limit reduction also bounds existing I.
}

void testRestoringAccelerationInSimplePendulum()
{
    // Illustrative plant only: ideal no-slip wheels, 10000 steps/m, 18 cm CoM.
    // This guards the acceleration integration and feedback sign, not real tuning.
    PidController pid;
    pid.targetDeg = 0; // Ideal plant balances at zero tilt.
    // Fixed reference-plant gains, independent of the user's live tuning defaults.
    pid.kp = 2500;
    pid.ki = 0;
    pid.kd = 150;
    constexpr float DT = 0.005f;
    float angleRad = 1 * DEG_TO_RAD_F;
    float angularRateRadS = 0;
    for (int index = 0; index < 1200; index++)
    {
        pid.update(angleRad * RAD_TO_DEG_F, angularRateRadS * RAD_TO_DEG_F, DT);
        float wheelAcceleration = pid.appliedAccelerationStepsS2 / 10000;
        float angularAcceleration = (9.81f * sinf(angleRad) - wheelAcceleration * cosf(angleRad)) / 0.18f;
        angularRateRadS += angularAcceleration * DT;
        angleRad += angularRateRadS * DT;
        assert(fabsf(angleRad) < 2 * DEG_TO_RAD_F);
    }
    assert(fabsf(angleRad) < 0.01f * DEG_TO_RAD_F);
}

void testPhysicalSpeedCap()
{
    constexpr WheelKinematics fullStep{0.100f, 200, 1, 1};
    constexpr WheelKinematics sixteenthStep{0.100f, 200, 16, 1};
    constexpr WheelKinematics geared{0.100f, 200, 1, 2};
    static_assert(fullStep.maximumPulseRate(0.10f) == 63, "Full-step hard cap must round down");
    static_assert(fullStep.maximumPulseRate(0.20f) == 127, "Increased full-step cap must round down");
    near(fullStep.speedFromPulseRate(200), 0.314159f, 0.000001f);
    near(fullStep.speedFromPulseRate(-200), -0.314159f, 0.000001f);
    near(sixteenthStep.speedFromPulseRate(3200), fullStep.speedFromPulseRate(200));
    near(geared.speedFromPulseRate(400), fullStep.speedFromPulseRate(200));
    for (float speedCapMps : {0.10f, 0.20f})
    {
        assert(fullStep.speedFromPulseRate(fullStep.maximumPulseRate(speedCapMps)) <= speedCapMps);
        assert(sixteenthStep.speedFromPulseRate(sixteenthStep.maximumPulseRate(speedCapMps)) <= speedCapMps);
        PidController pid;
        pid.maxRateStepsS = fullStep.maximumPulseRate(speedCapMps);
        for (int index = 0; index < 1000; index++)
        {
            float rate = pid.update(index < 500 ? 20 : -20, 0, 0.005f);
            assert(fabsf(fullStep.speedFromPulseRate(rate)) <= speedCapMps);
        }
    }
}

void testControllerAtPulseCeiling()
{
    // With the optional user cap disabled, the controller may exceed the old
    // 127 pulses/s cap but must stay within the 20 kHz generator's 10 kHz ceiling.
    PidController pid;
    pid.kp = 400;
    pid.ki = 0;
    pid.kd = 12;
    pid.maxRateStepsS = 10000;
    for (int index = 0; index < 1200; index++)
    {
        float rate = pid.update(index < 600 ? 20 : -20, 0, 0.005f);
        assert(fabsf(rate) <= 10000);
        if (index == 599) near(rate, 10000);
    }
    near(pid.outputStepsS, -10000);
    assert(pid.saturated);
    pid.reset();
    near(pid.outputStepsS, 0);
}

void testFallProtection()
{
    for (float zSign : {1.0f, -1.0f})
    {
        FallProtection protection;
        Vector3 upright{0, 0, zSign};
        assert(!protection.update(upright, upright, zSign, 0));
        assert(protection.uprightForArming(upright, upright, zSign, 0, 5));
        for (Vector3 fallen : {Vector3{1, 0, 0}, Vector3{-1, 0, 0},
                               Vector3{0, 1, 0}, Vector3{0, -1, 0}, Vector3{0, 0, -zSign}})
        {
            protection.latched = false;
            assert(protection.update(fallen, fallen, zSign, 0));
            assert(!protection.uprightForArming(fallen, fallen, zSign, 0, 5));
            assert(protection.update(upright, upright, zSign, 0)); // No automatic unlatch.
            protection.latched = false;
            assert(protection.update(upright, fallen, zSign, 0)); // Raw fall path beats filter lag.
            assert(!protection.uprightForArming(upright, fallen, zSign, 0, 5));
        }
        protection.latched = false;
        assert(!protection.update(upright, {1.5f, 0, 0}, zSign, 0)); // Ignore a non-1g impact in raw path.
        float tilt = 36 * DEG_TO_RAD_F;
        Vector3 leaning{sinf(tilt), 0, zSign * cosf(tilt)};
        assert(protection.update(leaning, upright, zSign, 0));
        protection.latched = false;
        tilt = 4 * DEG_TO_RAD_F;
        leaning = {sinf(tilt), 0, zSign * cosf(tilt)};
        assert(protection.uprightForArming(leaning, leaning, zSign, 0, 5));
        tilt = 8 * DEG_TO_RAD_F;
        leaning = {sinf(tilt), 0, zSign * cosf(tilt)};
        assert(!protection.uprightForArming(leaning, leaning, zSign, 0, 5));
        assert(protection.uprightForArming(leaning, leaning, zSign, 8, 5));
    }
}

void testFrontAndBackCalibrationPoseToUpright()
{
    for (float zSign : {1.0f, -1.0f})
    {
        for (float face : {1.0f, -1.0f})
        {
            AttitudeFilter filter;
            FallProtection protection;
            // Initial gravity comes from the lying pose; it is not zeroed.
            Vector3 lying{face, 0, 0};
            filter.reset(lying);
            near(filter.tiltDeg, 90 * face);
            assert(!protection.uprightForArming(filter.gravity, lying, zSign, 0, 5));
            for (int index = 1; index <= 200; index++)
            {
                float angle = index * 0.005f * 90 * DEG_TO_RAD_F;
                Vector3 acceleration{face * cosf(angle), 0, zSign * sinf(angle)};
                filter.update(acceleration, {0, face * zSign * 90, 0}, 0.005f);
            }
            Vector3 upright{0, 0, zSign};
            for (int index = 0; index < 200; index++) filter.update(upright, {}, 0.005f);
            near(filter.tiltDeg, 0, 0.2f);
            assert(protection.uprightForArming(filter.gravity, upright, zSign, 0, 5));
            // Opposite Z is inverted, even though its X tilt is also zero.
            assert(!protection.uprightForArming(filter.gravity, {0, 0, -zSign}, zSign, 0, 5));
        }
    }
}

void testOneShotAutomaticArming()
{
    StartupArming startup;
    assert(!startup.consumeIfReady(true, 100, 600100, 500000));
    startup.prepare(0);
    assert(startup.pending());
    assert(!startup.consumeIfReady(false, 100, 600100, 500000)); // Lying/moving/unhealthy.
    assert(!startup.consumeIfReady(true, 0, 600100, 500000)); // Stillness reset.
    assert(!startup.consumeIfReady(true, 100, 500099, 500000));
    assert(startup.consumeIfReady(true, 100, 500100, 500000));
    assert(!startup.consumeIfReady(true, 100, 600100, 500000)); // Needs a new fall/calibration authorization.
    startup.prepare(0);
    startup.cancel(); // Explicit stop/fault/target override.
    assert(!startup.consumeIfReady(true, 100, 600100, 500000));

    startup.prepare(0);
    startup.observeLink(4, true);
    assert(startup.owner() == 4 && startup.pending());
    startup.observeLink(0, false);
    assert(!startup.pending());
    startup.prepare(4);
    startup.observeLink(5, true); // A reconnect is not the original authorization.
    assert(!startup.pending());
    startup.prepare(4);
    startup.observeLink(4, false); // Heartbeat timeout.
    assert(!startup.pending());
    startup.prepare(0);
    startup.observeLink(0, false); // Standalone startup does not require a laptop.
    assert(startup.pending());
    startup.prepare(4); // Fresh explicit calibration authorizes a new start.
    startup.observeLink(4, true);
    assert(startup.consumeIfReady(true, UINT32_MAX - 300000, 300000, 500000));
}

void testAutomaticRearmingAfterFalls()
{
    StartupArming startup;
    for (int attempt = 0; attempt < 3; attempt++)
    {
        startup.onDisarm(true, "fallen", 4);
        assert(startup.pending() && startup.owner() == 4);
        startup.observeLink(4, true);
        assert(!startup.consumeIfReady(false, 0, 900000, 500000)); // Still lying.
        assert(!startup.consumeIfReady(true, 900000, 1399999, 500000));
        assert(startup.consumeIfReady(true, 900000, 1400000, 500000));
        assert(!startup.pending());
    }
    startup.onDisarm(true, "fallen", 4);
    startup.onDisarm(false, "user_stop", 0); // stop/fault revokes pending restart.
    assert(!startup.pending());
    startup.onDisarm(true, "imu_read_error", 4); // A fault while armed is not a fall recovery.
    assert(!startup.pending());
    startup.onDisarm(false, "fallen", 0); // Initial lying pose cannot authorize a start.
    assert(!startup.pending());
    startup.onDisarm(true, "fallen", 4);
    startup.observeLink(5, true); // Preserve the original Bluetooth owner.
    assert(!startup.pending());
    startup.onDisarm(true, "fallen", 0); // Standalone recovery remains available.
    startup.observeLink(0, false);
    assert(startup.consumeIfReady(true, 100, 500100, 500000));
}

void testFallThenFreefallRecoveryRegression()
{
    // Reproduce the hardware log: a fall first stops motors,
    // then handling produces an out-of-range/freefall sample while disarmed.
    StartupArming startup;
    startup.onDisarm(true, "fallen", 7);
    for (int index = 0; index < 20; index++)
    {
        startup.onDisarm(false, "imu_range_or_freefall", 0);
        assert(startup.pending() && startup.owner() == 7);
        assert(!startup.consumeIfReady(false, 0, 1000000, 500000));
    }
    startup.observeLink(7, true);
    assert(!startup.consumeIfReady(true, 1000000, 1499999, 500000));
    assert(startup.consumeIfReady(true, 1000000, 1500000, 500000));

    // Only a stop from active balancing creates recovery authorization.
    startup.onDisarm(false, "imu_range_or_freefall", 0);
    assert(!startup.pending());
    startup.onDisarm(true, "imu_range_or_freefall", 7);
    assert(startup.pending() && startup.owner() == 7);
    startup.onDisarm(false, "imu_range_or_freefall", 0);
    assert(startup.pending() && startup.owner() == 7);
    startup.observeLink(7, true);
    assert(!startup.consumeIfReady(false, 0, 1000000, 500000));
    assert(!startup.consumeIfReady(true, 1000000, 1499999, 500000));
    assert(startup.consumeIfReady(true, 1000000, 1500000, 500000));
    assert(!startup.pending());
    startup.onDisarm(true, "fallen", 7);
    startup.onDisarm(false, "user_stop", 0);
    startup.onDisarm(false, "imu_range_or_freefall", 0);
    assert(!startup.pending());
    startup.onDisarm(true, "imu_range_or_freefall", 0);
    startup.observeLink(0, false); // Standalone range/freefall recovery.
    assert(startup.consumeIfReady(true, 100, 500100, 500000));
    for (const char *reason : {"user_stop", "imu_read_error", "sensor_timeout",
                              "control_timing_gap", "wireless_lost", "invalid_attitude_recalibrate"})
    {
        startup.onDisarm(true, "imu_range_or_freefall", 7);
        startup.onDisarm(false, reason, 0);
        assert(!startup.pending());
    }
    startup.onDisarm(true, "imu_range_or_freefall", 7);
    startup.onDisarm(false, "imu_range_or_freefall", 0);
    startup.observeLink(0, false);
    assert(!startup.pending()); // Original Bluetooth supervision remains intact.
}

int main()
{
    testStationaryAndVibration();
    testGyroRotationAndUpsideDownMount();
    testAccelerometerCorrection();
    testMagneticRejectionAndHeadingIsolation();
    testPidTermsAndNoTargetDerivativeKick();
    testInvalidPidInputs();
    testInvalidFallInputs();
    testSaturationSlewAndAntiWindup();
    testRestoringAccelerationInSimplePendulum();
    testPhysicalSpeedCap();
    testControllerAtPulseCeiling();
    testFallProtection();
    testFrontAndBackCalibrationPoseToUpright();
    testOneShotAutomaticArming();
    testAutomaticRearmingAfterFalls();
    testFallThenFreefallRecoveryRegression();
    puts("All balance controller tests passed.");
}
