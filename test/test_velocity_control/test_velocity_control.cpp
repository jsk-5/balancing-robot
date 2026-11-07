#include <VelocityController.h>
#include <assert.h>
#include <stdio.h>
#include <initializer_list>

using namespace balance;
constexpr WheelKinematics WHEELS{0.100f, 200, 8, 1};

void testEstimationAndLimits()
{
    VelocityController velocity;
    velocity.maxLeanDeg = 5; // Exercise a configured bound independently of defaults.
    velocity.reset(UINT32_MAX - 5, UINT32_MAX - 2, UINT32_MAX - 20000);
    assert(!velocity.update(4, UINT32_MAX - 2, 9999, 1, WHEELS, 0, false));
    assert(velocity.update(4, UINT32_MAX - 2, 29999, 1, WHEELS, 0, false));
    float expected = WHEELS.speedFromPulseRate(10 / 0.05f);
    assert(fabsf(velocity.rawMps - expected) < 0.00001f);
    assert(velocity.offsetDeg < 0); // Forward movement requests lean-back braking.
    assert(fabsf(velocity.offsetDeg) <= velocity.slewDegS * 0.05f + 0.00001f);
    velocity.reset(0, 0, 0);
    velocity.update(10, 0, 50000, -1, WHEELS, 0, false);
    assert(velocity.rawMps < 0 && velocity.offsetDeg > 0); // sign -1 mapping.
    velocity.reset(0, 0, 0);
    for (uint32_t index = 1; index < 1000; index++)
    {
        velocity.update(index * 1000, 0, index * 50000, 1, WHEELS, 0, false);
        assert(velocity.offsetDeg >= -5 && velocity.offsetDeg <= 5);
    }
    assert(velocity.limited);
    assert(fabsf(velocity.offsetDeg + 5) < 0.00001f);
    velocity.maxLeanDeg = 100;
    velocity.slewDegS = 2000;
    velocity.kp = 1000;
    PidController pid;
    for (float base : {-10.0f, 0.8f, 10.0f})
    {
        pid.targetDeg = base;
        for (float direction : {-1.0f, 1.0f})
        {
            velocity.reset(0, 0, 0);
            velocity.targetMps = direction * 0.3f;
            velocity.update(0, 0, 50000, 1, WHEELS, base, false);
            assert(velocity.limited);
            pid.update(0, 0, 0.005f, velocity.offsetDeg);
            float expected = direction > 0 ? fminf(34, base + 34) : fmaxf(-34, base - 34);
            assert(fabsf(pid.effectiveTargetDeg - expected) < 0.00001f);
            assert(fabsf(pid.effectiveTargetDeg - base) < FALL_ANGLE_DEG);
            // Inner clamp protects callers independently of the outer loop.
            pid.update(0, 0, 0.005f, direction * 100);
            assert(fabsf(pid.effectiveTargetDeg - expected) < 0.00001f);
        }
    }
    velocity.enabled = false;
    velocity.update(0, 2000, 100000, 1, WHEELS, 0, false);
    assert(velocity.offsetDeg == 0 && velocity.iTerm == 0);
    velocity.reset(100, 100, 1000000);
    assert(velocity.estimatedMps == 0 && velocity.offsetDeg == 0);
}

void testIntegralProtection()
{
    VelocityController velocity;
    velocity.kp = 0;
    velocity.ki = 1;
    velocity.targetMps = 0.1f;
    velocity.reset(0, 0, 0);
    velocity.update(0, 0, 50000, 1, WHEELS, 0, true);
    assert(velocity.iTerm == 0); // Inner saturation prevents windup.
    velocity.update(0, 0, 100000, 1, WHEELS, 0, false);
    assert(velocity.iTerm > 0);
    float previous = velocity.iTerm;
    velocity.targetMps = -0.1f;
    velocity.update(0, 0, 150000, 1, WHEELS, 0, true);
    assert(velocity.iTerm < previous); // Unwinding remains possible.
}

void testBrakingInIdealPlant(bool enabled, float initialMps, float integralGain)
{
    PidController pid;
    pid.targetDeg = 0; // Ideal plant has its centre of mass directly above the axle.
    pid.ki = integralGain;
    VelocityController velocity;
    // Fixed reference-plant tuning, independent of hardware tuning defaults.
    velocity.kp = 4.5f;
    velocity.maxLeanDeg = 5;
    velocity.slewDegS = 2;
    velocity.enabled = enabled;
    velocity.reset(0, 0, 0);
    constexpr float DT = 0.005f;
    float angle = 0, angularRate = 0;
    pid.outputStepsS = initialMps * WHEELS.pulsesPerMeter();
    double forward = 0, reverse = 0;
    for (uint32_t index = 1; index <= 4000; index++)
    {
        float pulseRate = pid.outputStepsS;
        if (pulseRate >= 0) forward += pulseRate * DT;
        else reverse -= pulseRate * DT;
        velocity.update(static_cast<uint32_t>(forward), static_cast<uint32_t>(reverse), index * 5000,
                        1, WHEELS, pid.targetDeg, pid.saturated || pid.accelerationLimited);
        pid.update(angle * RAD_TO_DEG_F, angularRate * RAD_TO_DEG_F, DT, velocity.offsetDeg);
        float acceleration = pid.appliedAccelerationStepsS2 / WHEELS.pulsesPerMeter();
        angularRate += (9.81f * sinf(angle) - acceleration * cosf(angle)) / 0.18f * DT;
        angle += angularRate * DT;
        assert(fabsf(angle * RAD_TO_DEG_F) < 10);
    }
    float finalMps = WHEELS.speedFromPulseRate(pid.outputStepsS);
    printf("Ideal plant: enabled=%d Ki=%.0f initial=%.3f final=%.5f tilt=%.4f\n",
           enabled, integralGain, initialMps, finalMps, angle * RAD_TO_DEG_F);
    if (enabled) assert(fabsf(finalMps) < 0.02f);
    else assert(fabsf(finalMps - initialMps) < 0.001f);
}

int main()
{
    testEstimationAndLimits();
    testIntegralProtection();
    for (float initial : {0.15f, -0.15f})
        for (float ki : {0.0f, 100.0f}) testBrakingInIdealPlant(true, initial, ki);
    testBrakingInIdealPlant(false, 0.15f, 100);
    puts("All velocity control tests passed (ideal plant only).");
}
