#pragma once

#include <BalanceController.h>
#include <stdint.h>

namespace balance
{
// Open-loop wheel-speed estimate from emitted pulses, not encoder feedback.
// Positive pulses are mapped back into the same direction as positive tilt.
class VelocityController
{
public:
    static constexpr uint32_t INTERVAL_US = 50000; // Outer loop: 20 Hz.
    bool enabled = true;
    float targetMps = 0;
    float kp = 10; // deg / (m/s)
    float ki = 0; // deg / ((m/s) * s); start with proportional control.
    float maxLeanDeg = 20;
    float slewDegS = 100;
    float estimatedMps = 0;
    float rawMps = 0;
    float offsetDeg = 0;
    float pTerm = 0;
    float iTerm = 0;
    bool limited = false;

    void reset(uint32_t forward, uint32_t reverse, uint32_t nowUs)
    {
        lastForward = forward;
        lastReverse = reverse;
        lastUpdateUs = nowUs;
        estimatedMps = rawMps = offsetDeg = pTerm = iTerm = 0;
        limited = false;
    }

    bool update(uint32_t forward, uint32_t reverse, uint32_t nowUs, int driveSign,
                const WheelKinematics &wheels, float baseTargetDeg, bool innerLimited)
    {
        uint32_t elapsedUs = nowUs - lastUpdateUs;
        if (elapsedUs < INTERVAL_US) return false;
        float dt = elapsedUs * 0.000001f;
        // Separate unsigned counters avoid signed overflow and wrap safely.
        float pulses = static_cast<float>(uint32_t(forward - lastForward))
                       - static_cast<float>(uint32_t(reverse - lastReverse));
        lastForward = forward;
        lastReverse = reverse;
        lastUpdateUs = nowUs;
        rawMps = wheels.speedFromPulseRate(pulses * driveSign / dt);
        estimatedMps += dt / (0.15f + dt) * (rawMps - estimatedMps);
        if (!enabled)
        {
            offsetDeg = pTerm = iTerm = 0;
            limited = false;
            return true;
        }
        float low = fmaxf(-maxLeanDeg, fmaxf(-MAX_CONTROL_TARGET_DEG,
                                           -MAX_CONTROL_TARGET_DEG - baseTargetDeg));
        float high = fminf(maxLeanDeg, fminf(MAX_CONTROL_TARGET_DEG,
                                           MAX_CONTROL_TARGET_DEG - baseTargetDeg));
        // The angle PID controls acceleration. A negative target angle first
        // drives wheels forward to lean back, then brakes forward velocity.
        float error = targetMps - estimatedMps;
        pTerm = kp * error;
        iTerm = ki == 0 ? 0 : std::clamp(iTerm, low, high);
        float deltaI = ki * error * dt;
        float candidateI = std::clamp(iTerm + deltaI, low, high);
        float requested = pTerm + candidateI;
        float step = slewDegS * dt;
        bool pushesLimit = (deltaI > 0 && (requested > high || requested > offsetDeg + step))
                           || (deltaI < 0 && (requested < low || requested < offsetDeg - step));
        bool unwinds = (iTerm > 0 && deltaI < 0) || (iTerm < 0 && deltaI > 0);
        if (!pushesLimit && (!innerLimited || unwinds)) iTerm = candidateI;
        requested = pTerm + iTerm;
        float bounded = std::clamp(requested, low, high);
        float previous = offsetDeg;
        offsetDeg = std::clamp(std::clamp(bounded, previous - step, previous + step), low, high);
        limited = requested < low || requested > high || fabsf(offsetDeg - bounded) > 0.00001f;
        return true;
    }

private:
    uint32_t lastForward = 0;
    uint32_t lastReverse = 0;
    uint32_t lastUpdateUs = 0;
};
}
