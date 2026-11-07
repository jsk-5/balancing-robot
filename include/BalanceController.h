#pragma once

#include <algorithm>
#include <math.h>

namespace balance
{
constexpr float PI_F = 3.14159265358979323846f;
constexpr float DEG_TO_RAD_F = PI_F / 180.0f;
constexpr float RAD_TO_DEG_F = 180.0f / PI_F;
constexpr float FALL_ANGLE_DEG = 35;
constexpr float MAX_CONTROL_TARGET_DEG = FALL_ANGLE_DEG - 1;

struct Vector3
{
    float x = 0;
    float y = 0;
    float z = 0;

    Vector3 operator+(Vector3 other) const { return {x + other.x, y + other.y, z + other.z}; }
    Vector3 operator-(Vector3 other) const { return {x - other.x, y - other.y, z - other.z}; }
    Vector3 operator*(float scale) const { return {x * scale, y * scale, z * scale}; }
    float dot(Vector3 other) const { return x * other.x + y * other.y + z * other.z; }
    Vector3 cross(Vector3 other) const
    {
        return {y * other.z - z * other.y, z * other.x - x * other.z, x * other.y - y * other.x};
    }
    float norm() const { return sqrtf(dot(*this)); }
    Vector3 normalized() const
    {
        float length = norm();
        return length > 0.000001f ? *this * (1.0f / length) : Vector3{0, 0, 1};
    }
    bool finite() const { return isfinite(x) && isfinite(y) && isfinite(z); }
};

inline float wrapDegrees(float angle)
{
    return remainderf(angle, 360.0f);
}

struct WheelKinematics
{
    float diameterM;
    int fullStepsPerMotorRevolution;
    int microsteps;
    float motorRevolutionsPerWheelRevolution;

    constexpr float pulsesPerMeter() const
    {
        return fullStepsPerMotorRevolution * microsteps * motorRevolutionsPerWheelRevolution
               / (PI_F * diameterM);
    }
    constexpr float speedFromPulseRate(float pulsesPerSecond) const
    {
        return pulsesPerSecond / pulsesPerMeter();
    }
    constexpr int maximumPulseRate(float speedMps) const
    {
        // Round DOWN so pulse quantization cannot exceed the requested speed cap.
        return static_cast<int>(speedMps * pulsesPerMeter());
    }
};

class FallProtection
{
public:
    bool latched = false;
    float fallAngleDeg = FALL_ANGLE_DEG;
    float sideAngleDeg = 45;
    float rawFallAngleDeg = 60;

    bool update(Vector3 gravity, Vector3 accelerationG, float uprightZSign, float targetDeg)
    {
        if (!gravity.finite() || !accelerationG.finite() || gravity.norm() < 0.5f)
        {
            latched = true;
            return true;
        }
        gravity = gravity.normalized();
        float tiltDeg = asinf(std::clamp(gravity.x, -1.0f, 1.0f)) * RAD_TO_DEG_F;
        float accelerationNorm = accelerationG.norm();
        // A second, unfiltered path catches an obvious tip-over while the
        // complementary filter is still converging. Ignore impact/translation
        // samples whose acceleration magnitude is far from stationary gravity.
        bool rawFallen = accelerationNorm >= 0.75f && accelerationNorm <= 1.25f
                         && uprightZSign * accelerationG.z / accelerationNorm
                            < cosf(rawFallAngleDeg * DEG_TO_RAD_F);
        if (fabsf(tiltDeg - targetDeg) > fallAngleDeg
            || uprightZSign * gravity.z < cosf(sideAngleDeg * DEG_TO_RAD_F) || rawFallen)
        {
            latched = true;
        }
        return latched;
    }

    bool uprightForArming(Vector3 gravity, Vector3 accelerationG, float uprightZSign,
                          float targetDeg, float toleranceDeg) const
    {
        float norm = accelerationG.norm();
        if (!gravity.finite() || !accelerationG.finite() || gravity.norm() < 0.5f
            || norm < 0.85f || norm > 1.15f)
        {
            return false;
        }
        float targetRad = targetDeg * DEG_TO_RAD_F;
        Vector3 targetGravity{sinf(targetRad), 0, uprightZSign * cosf(targetRad)};
        float threshold = cosf(toleranceDeg * DEG_TO_RAD_F);
        return gravity.normalized().dot(targetGravity) >= threshold
               && accelerationG.normalized().dot(targetGravity) >= threshold;
    }
};

// Gravity-vector complementary fusion represents tilt without Euler-axis sign
// assumptions. Heading is fused separately, so motor magnetic fields cannot
// directly corrupt the gravity estimate used by the balance PID.
class AttitudeFilter
{
public:
    Vector3 gravity{0, 0, 1};
    Vector3 gyroDps;
    float tiltDeg = 0;
    float tiltRateDps = 0;
    float accelTiltDeg = 0;
    float accelNormG = 1;
    float accelTrust = 1;
    float headingDeg = 0;
    float magNormUt = 0;
    float temperatureC = 0;
    bool headingValid = false;
    float fusionTauS = 0.5f;
    float rateCutoffHz = 30.0f;

    void reset(Vector3 acceleration)
    {
        gravity = acceleration.normalized();
        gyroDps = {};
        tiltDeg = asinf(std::clamp(gravity.x, -1.0f, 1.0f)) * RAD_TO_DEG_F;
        tiltRateDps = 0;
        headingValid = false;
        magneticReferenceUt = 0;
    }

    void update(Vector3 acceleration, Vector3 gyro, float dt)
    {
        float rateAlpha = dt / (dt + 1.0f / (2.0f * PI_F * rateCutoffHz));
        gyroDps = gyroDps + (gyro - gyroDps) * rateAlpha;
        Vector3 omega = gyroDps * DEG_TO_RAD_F;
        float speed = omega.norm();
        // A fixed world gravity vector rotates opposite to the body's angular velocity.
        if (speed > 0.000001f)
        {
            Vector3 axis = omega * (1.0f / speed);
            float angle = speed * dt;
            gravity = gravity * cosf(angle) - axis.cross(gravity) * sinf(angle)
                      + axis * (axis.dot(gravity) * (1.0f - cosf(angle)));
        }
        accelNormG = acceleration.norm();
        accelTrust = std::clamp(1.0f - fabsf(accelNormG - 1.0f) / 0.2f, 0.0f, 1.0f);
        float correction = (1.0f - expf(-dt / fusionTauS)) * accelTrust;
        gravity = (gravity * (1.0f - correction) + acceleration.normalized() * correction).normalized();
        tiltDeg = asinf(std::clamp(gravity.x, -1.0f, 1.0f)) * RAD_TO_DEG_F;
        accelTiltDeg = atan2f(acceleration.x, hypotf(acceleration.y, acceleration.z)) * RAD_TO_DEG_F;
        // Derivative of asin(gravity.x), including cross-axis rotation and either Z mounting.
        tiltRateDps = gravity.cross(gyroDps).x / fmaxf(0.1f, hypotf(gravity.y, gravity.z));
        headingDeg = wrapDegrees(headingDeg + gyroDps.dot(gravity) * dt);
    }

    bool updateMagneticHeading(Vector3 magneticUt, float dt)
    {
        magNormUt = magneticUt.norm();
        // Reject obvious magnetic interference and large changes from the initial field.
        if (!magneticUt.finite() || magNormUt < 15 || magNormUt > 85)
        {
            return false;
        }
        if (magneticReferenceUt > 0 && fabsf(magNormUt / magneticReferenceUt - 1.0f) > 0.2f)
        {
            return false;
        }
        Vector3 forward = (Vector3{1, 0, 0} - gravity * gravity.x).normalized();
        Vector3 right = gravity.cross(forward);
        float north = magneticUt.dot(forward);
        float east = magneticUt.dot(right);
        if (hypotf(north, east) < 5)
        {
            return false;
        }
        float magneticHeadingDeg = atan2f(-east, north) * RAD_TO_DEG_F;
        if (!headingValid)
        {
            headingDeg = magneticHeadingDeg;
            magneticReferenceUt = magNormUt;
            headingValid = true;
        }
        else
        {
            // Slow heading-only correction. Never feed magnetic errors into gravity.
            headingDeg = wrapDegrees(headingDeg + (1.0f - expf(-dt / 2.0f))
                                     * wrapDegrees(magneticHeadingDeg - headingDeg));
        }
        return true;
    }

private:
    float magneticReferenceUt = 0;
};

class PidController
{
public:
    // PID output is acceleration, not velocity: steps/s^2/deg,
    // steps/s^2/(deg*s), and steps/s^2/(deg/s).
    float kp = 1400;
    float ki = 0;
    float kd = 70;
    float targetDeg = 0.8; // User's neutral balance angle.
    float effectiveTargetDeg = 0;
    float maxRateStepsS = 10000;
    float maxAccelerationStepsS2 = 30000;
    float errorDeg = 0;
    float pTerm = 0;
    float iTerm = 0;
    float dTerm = 0;
    float rawAccelerationStepsS2 = 0;
    float appliedAccelerationStepsS2 = 0;
    float outputStepsS = 0;
    bool saturated = false;
    bool accelerationLimited = false;

    void reset()
    {
        errorDeg = pTerm = iTerm = dTerm = rawAccelerationStepsS2 = appliedAccelerationStepsS2 = outputStepsS = 0;
        saturated = accelerationLimited = false;
        effectiveTargetDeg = targetDeg;
    }

    float update(float tiltDeg, float tiltRateDps, float dt, float targetOffsetDeg = 0)
    {
        // Reject invalid inputs before clamping; the caller disarms on a
        // non-finite result before converting it into a motor command.
        if (!isfinite(tiltDeg) || !isfinite(tiltRateDps) || !isfinite(dt) || dt <= 0
            || !isfinite(targetDeg) || !isfinite(targetOffsetDeg)
            || !isfinite(iTerm) || !isfinite(outputStepsS))
        {
            return NAN;
        }
        // Accelerate the wheels into the lean. A stepper velocity command is
        // integrated from acceleration; PD can then provide restoring force and
        // damping without relying on angle-integral gain for the restoring term.
        // Stay below the fall angle relative to both upright and neutral trim.
        effectiveTargetDeg = std::clamp(targetDeg + targetOffsetDeg,
                                   fmaxf(-MAX_CONTROL_TARGET_DEG, targetDeg - MAX_CONTROL_TARGET_DEG),
                                   fminf(MAX_CONTROL_TARGET_DEG, targetDeg + MAX_CONTROL_TARGET_DEG));
        errorDeg = tiltDeg - effectiveTargetDeg;
        pTerm = kp * errorDeg;
        dTerm = kd * tiltRateDps;
        iTerm = std::clamp(iTerm, -0.3f * maxAccelerationStepsS2, 0.3f * maxAccelerationStepsS2);
        float deltaI = ki * errorDeg * dt;
        float candidateI = std::clamp(iTerm + deltaI, -0.3f * maxAccelerationStepsS2,
                                 0.3f * maxAccelerationStepsS2);
        float candidateRaw = pTerm + candidateI + dTerm;
        float candidateAcceleration = std::clamp(candidateRaw, -maxAccelerationStepsS2, maxAccelerationStepsS2);
        float candidateRate = outputStepsS + candidateAcceleration * dt;
        bool pushesPositiveLimit = deltaI > 0 && (candidateRaw > maxAccelerationStepsS2
                                                   || candidateRate > maxRateStepsS);
        bool pushesNegativeLimit = deltaI < 0 && (candidateRaw < -maxAccelerationStepsS2
                                                   || candidateRate < -maxRateStepsS);
        // Freeze integral growth into either acceleration or speed saturation,
        // but always allow integral unwinding. Cap I at 30% of max acceleration.
        if (ki == 0)
        {
            iTerm = 0;
        }
        else if (!pushesPositiveLimit && !pushesNegativeLimit)
        {
            iTerm = candidateI;
        }
        rawAccelerationStepsS2 = pTerm + iTerm + dTerm;
        float acceleration = std::clamp(rawAccelerationStepsS2, -maxAccelerationStepsS2, maxAccelerationStepsS2);
        accelerationLimited = fabsf(rawAccelerationStepsS2) > maxAccelerationStepsS2;
        float requestedRate = outputStepsS + acceleration * dt;
        float previousRate = outputStepsS;
        outputStepsS = std::clamp(requestedRate, -maxRateStepsS, maxRateStepsS);
        saturated = fabsf(requestedRate) > maxRateStepsS;
        appliedAccelerationStepsS2 = (outputStepsS - previousRate) / dt;
        return outputStepsS;
    }
};
}
