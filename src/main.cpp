#include <Arduino.h>
#include <Wire.h>
#include <MPU9250.h>
#include <BalanceController.h>
#include <StartupArming.h>
#include <VelocityController.h>
#include <RamCapture.h>
#include <TuningTransport.h>
#include <soc/gpio_struct.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <new>
#include <esp_heap_caps.h>

#if CONFIG_FREERTOS_UNICORE
#error "Wireless balancing requires a dual-core ESP32"
#endif
static_assert(configTICK_RATE_HZ >= 1000, "Control scheduling requires a 1 ms RTOS tick");

using balance::Vector3;

const int STEP_1 = 4;
const int DIR_1 = 16;
const int STEP_2 = 5;
const int DIR_2 = 18;
const int SDA_PIN = 21;
const int SCL_PIN = 23;
const uint8_t MPU_ADDRESS = 0x68;
const uint8_t MAG_ADDRESS = 0x0C;
const bool INVERT_MOTOR_1 = true;
const bool INVERT_MOTOR_2 = false;
// Optional: connect BOTH DRV8825 nENBL inputs to this GPIO to release holding
// torque when disarmed. -1 means no enable wire; stopping still cuts all steps.
const int MOTOR_ENABLE_PIN = -1;
constexpr float WHEEL_DIAMETER_MM = 100.0f;
constexpr int MOTOR_FULL_STEPS_PER_REV = 200; // 1.8-degree motors.
constexpr int MOTOR_MICROSTEPS = 8; // MODE0/1 +3.3v 1/8step.
constexpr float MOTOR_REVS_PER_WHEEL_REV = 1.0f; // Direct-drive wheels.
constexpr uint32_t STEP_TICK_HZ = 20000;
// One high tick and one low tick per pulse. This is the pulse-generator ceiling,
// not a physical wheel-speed cap or a guaranteed achievable motor speed.
constexpr int MAX_STEP_RATE_STEPS_S = STEP_TICK_HZ / 2;
constexpr balance::WheelKinematics WHEEL_KINEMATICS{
    WHEEL_DIAMETER_MM / 1000.0f, MOTOR_FULL_STEPS_PER_REV,
    MOTOR_MICROSTEPS, MOTOR_REVS_PER_WHEEL_REV};
static_assert(WHEEL_DIAMETER_MM > 0 && MOTOR_FULL_STEPS_PER_REV > 0
              && MOTOR_MICROSTEPS > 0 && MOTOR_REVS_PER_WHEEL_REV > 0, "Invalid wheel/motor configuration");
const uint32_t CONTROL_INTERVAL_US = 5000; // 200 Hz control; IMU samples at 500 Hz.
const uint32_t SENSOR_TIMEOUT_US = 25000;
const uint32_t MAX_CONTROL_GAP_US = 20000;
const uint32_t LOG_INTERVAL_MS = 100;
const uint32_t STEP_WATCHDOG_TICKS = STEP_TICK_HZ / 20; // 50 ms, independent of loop().
const uint32_t STEP_MASK = (1UL << STEP_1) | (1UL << STEP_2);
const uint32_t DIR_MASK = (1UL << DIR_1) | (1UL << DIR_2);
const float FALL_ANGLE_DEG = 35;
const float ARM_ANGLE_DEG = 5;
const uint32_t UPRIGHT_HOLD_US = 500000;
const char TELEMETRY_HEADER[] = "ms,state,tilt_deg,acc_tilt_deg,rate_dps,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,acc_norm_g,acc_trust,heading_deg,mag_uT,mag_ok,temp_C,target_deg,error_deg,P,I,D,raw_accel_steps_s2,applied_accel_steps_s2,cmd_steps_s,saturated,accel_limited,dt_us,missed,i2c_errors,dropped_logs,kp,ki,kd,cmd_m_s,fall_latched,velocity_est_m_s,velocity_target_m_s,base_target_deg,effective_target_deg,velocity_offset_deg,velocity_P,velocity_I,velocity_limited\n";

// Up to 10 seconds at 200 Hz. Reserve radio memory BEFORE sizing capture;
// the WROOM32 has no PSRAM and a fixed 96 KB reservation can starve Bluedroid.
constexpr size_t MAX_CAPTURE_CAPACITY = 2000;
constexpr size_t CAPTURE_HEAP_RESERVE_BYTES = 64 * 1024;
balance::CaptureRing *ramCapture = nullptr;
balance::CaptureSample *captureStorage = nullptr;
const char CAPTURE_HEADER[] = "capture_us,dt_us,tilt_deg,rate_dps,target_deg,P,I,D,raw_accel_steps_s2,applied_accel_steps_s2,cmd_steps_s,flags,base_target_deg,velocity_est_m_s,velocity_target_m_s\n";
const char *captureReason = "none";
bool captureDumpActive = false;
size_t captureDumpIndex = 0;
uint8_t captureDumpStage = 0;
uint32_t captureDumpCrc = 0xffffffff;
uint32_t captureDumpSession = 0;
uint32_t commandSession = 0;
uint32_t armedSession = 0; // USB arm has no wireless lease.
uint32_t controlMaxUs = 0;
uint32_t controlMinIntervalUs = UINT32_MAX;
uint32_t controlMaxIntervalUs = 0;
uint32_t controlOverruns = 0;
uint32_t controlRuns = 0;

MPU9250 mpu;
balance::AttitudeFilter attitude;
balance::PidController pid;
balance::VelocityController velocity;
balance::FallProtection fallProtection;
Vector3 gyroBiasDps;
Vector3 accelerationG;
Vector3 measuredGyroDps;
Vector3 magFactoryScale{1, 1, 1};
// Confirmed in previous successful upright calibration logs. Lying-down
// calibration must never infer this sign from the near-horizontal sensor Z.
constexpr float UPRIGHT_Z_SIGN = 1;
balance::StartupArming startupArming;
int driveSign = 1;
bool calibrated = false;
bool imuHealthy = false;
bool armed = false;
bool loggingEnabled = false; // Optional slow live diagnostics; RAM capture is separate.
const char *stateReason = "boot";
uint32_t lastSampleUs = 0;
uint32_t lastPollUs = 0;
uint32_t lastMagPollUs = 0;
uint32_t lastMagAcceptedUs = 0;
uint32_t lastMagCorrectionUs = 0;
uint32_t lastLogMs = 0;
uint32_t sampleDtUs = 0;
uint32_t missedPeriods = 0;
uint32_t i2cErrors = 0;
uint32_t droppedLogs = 0;
int commandedStepsS = 0;
int userRateLimitStepsS = 0; // Optional serial 'limit': 0 disables the extra speed cap.
bool magAccepted = false;
uint32_t uprightSinceUs = 0;

hw_timer_t *stepTimer = nullptr;
portMUX_TYPE motorMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t timerRateStepsS = 0;
volatile uint32_t timerWatchdogTicks = 0;
volatile bool timerTimedOut = false;
volatile bool motorOutputEnabled = false;
volatile uint32_t forwardPulses = 0;
volatile uint32_t reversePulses = 0;

// All pins are below GPIO32 on this ESP32. Direct GPIO writes keep the ISR short.
void ARDUINO_ISR_ATTR stepInterrupt()
{
    static uint32_t phase = 0;
    static bool pulseHigh = false;
    static int previousSign = 0;
    portENTER_CRITICAL_ISR(&motorMux);
    int32_t rate = timerRateStepsS;
    if (!motorOutputEnabled) rate = 0;
    if (timerWatchdogTicks > 0)
    {
        timerWatchdogTicks = timerWatchdogTicks - 1;
    }
    else if (rate != 0)
    {
        timerRateStepsS = 0;
        timerTimedOut = true;
        rate = 0;
    }
    bool wasHigh = pulseHigh;
    GPIO.out_w1tc = STEP_MASK;
    pulseHigh = false;
    int sign = rate > 0 ? 1 : rate < 0 ? -1 : 0;
    if (sign == 0 || sign != previousSign)
    {
        phase = 0;
        previousSign = sign;
        if (sign != 0)
        {
            uint32_t highMask = 0;
            if ((sign > 0) != INVERT_MOTOR_1) highMask |= 1UL << DIR_1;
            if ((sign > 0) != INVERT_MOTOR_2) highMask |= 1UL << DIR_2;
            GPIO.out_w1tc = DIR_MASK;
            GPIO.out_w1ts = highMask;
        }
        // At least 50 us direction setup, and a low STEP phase before reversing.
        portEXIT_CRITICAL_ISR(&motorMux);
        return;
    }
    phase += rate > 0 ? rate : -rate;
    if (phase >= STEP_TICK_HZ && !wasHigh)
    {
        phase -= STEP_TICK_HZ;
        GPIO.out_w1ts = STEP_MASK;
        pulseHigh = true;
        if (sign > 0) forwardPulses = forwardPulses + 1;
        else reversePulses = reversePulses + 1;
    }
    portEXIT_CRITICAL_ISR(&motorMux);
}

void commandMotors(int stepsS)
{
    portENTER_CRITICAL(&motorMux);
    if (!motorOutputEnabled) stepsS = 0;
    int maximumStepsS = userRateLimitStepsS == 0 ? MAX_STEP_RATE_STEPS_S : userRateLimitStepsS;
    stepsS = constrain(stepsS, -maximumStepsS, maximumStepsS);
    commandedStepsS = stepsS;
    timerRateStepsS = stepsS;
    timerWatchdogTicks = STEP_WATCHDOG_TICKS;
    portEXIT_CRITICAL(&motorMux);
}

void resetVelocity()
{
    portENTER_CRITICAL(&motorMux);
    uint32_t forward = forwardPulses;
    uint32_t reverse = reversePulses;
    portEXIT_CRITICAL(&motorMux);
    velocity.reset(forward, reverse, micros());
}

// Skip messages rather than waiting for transport output during control.
void message(const char *format, ...) __attribute__((format(printf, 1, 2)));
void message(const char *format, ...)
{
    char line[512];
    va_list arguments;
    va_start(arguments, format);
    int length = vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    if (length >= static_cast<int>(sizeof(line))) line[sizeof(line) - 2] = '\n';
    if (!tuningTransport.broadcast(line)) droppedLogs++;
}

void recordCapture(bool terminal = false)
{
    uint32_t flags = 0;
    if (armed) flags |= balance::CAPTURE_ARMED;
    if (pid.saturated) flags |= balance::CAPTURE_SPEED_LIMITED;
    if (pid.accelerationLimited) flags |= balance::CAPTURE_ACCEL_LIMITED;
    if (fallProtection.latched) flags |= balance::CAPTURE_FALL_LATCHED;
    if (terminal) flags |= balance::CAPTURE_TERMINAL;
    ramCapture->push({micros(), sampleDtUs, attitude.tiltDeg, attitude.tiltRateDps,
                     pid.effectiveTargetDeg, pid.pTerm, pid.iTerm, pid.dTerm,
                     pid.rawAccelerationStepsS2, pid.appliedAccelerationStepsS2,
                     commandedStepsS, flags, pid.targetDeg, velocity.estimatedMps, velocity.targetMps});
}

void disarm(const char *reason)
{
    bool wasArmed = armed;
    startupArming.onDisarm(wasArmed, reason, armedSession);
    bool changed = armed || strcmp(stateReason, reason) != 0;
    armed = false;
    armedSession = 0;
    uprightSinceUs = 0;
    // Gate the ISR and cut STEP immediately, bypassing every PID/slew limit.
    portENTER_CRITICAL(&motorMux);
    motorOutputEnabled = false;
    timerRateStepsS = 0;
    GPIO.out_w1tc = STEP_MASK;
    portEXIT_CRITICAL(&motorMux);
    if (MOTOR_ENABLE_PIN >= 0) digitalWrite(MOTOR_ENABLE_PIN, HIGH);
    // Preserve the last PID terms and requested speed before disarm resets them.
    // The terminal row is marked disarmed; its command is the pre-stop request.
    if (wasArmed && ramCapture->enabled && !ramCapture->frozen)
    {
        recordCapture(true);
        ramCapture->frozen = true;
        captureReason = reason;
    }
    commandMotors(0);
    pid.reset();
    resetVelocity();
    stateReason = reason;
    if (changed) message("# DISARMED: %s\n", reason);
    if (changed && startupArming.pending())
        message("# Stand upright and hold still 0.5 s to rearm automatically. 'stop' cancels.\n");
}

void beginCaptureDump()
{
    disarm("capture_dump");
    loggingEnabled = false;
    if (!ramCapture->frozen) captureReason = "capture_dump";
    ramCapture->frozen = true;
    captureDumpIndex = 0;
    captureDumpStage = 0;
    captureDumpCrc = 0xffffffff;
    captureDumpSession = commandSession;
    captureDumpActive = true;
}

void sendCaptureDump()
{
    if (!captureDumpActive) return;
    char line[512];
    if (captureDumpStage == 0)
        snprintf(line, sizeof(line), "# CAPTURE_BEGIN version=2 count=%lu overwritten=%lu reason=%s\n",
                 static_cast<unsigned long>(ramCapture->count),
                 static_cast<unsigned long>(ramCapture->overwritten), captureReason);
    else if (captureDumpStage == 1)
        snprintf(line, sizeof(line), "%s", CAPTURE_HEADER);
    else if (captureDumpIndex < ramCapture->count)
    {
        const balance::CaptureSample &sample = ramCapture->at(captureDumpIndex);
        snprintf(line, sizeof(line), "%lu,%lu,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%ld,%lu,%.5f,%.5f,%.5f\n",
                 static_cast<unsigned long>(sample.timeUs), static_cast<unsigned long>(sample.dtUs),
                 sample.tiltDeg, sample.rateDps, sample.targetDeg,
                 sample.pTerm, sample.iTerm, sample.dTerm,
                 sample.rawAccelerationStepsS2, sample.appliedAccelerationStepsS2,
                 static_cast<long>(sample.commandStepsS), static_cast<unsigned long>(sample.flags),
                 sample.baseTargetDeg, sample.velocityMps, sample.targetVelocityMps);
    }
    else
        snprintf(line, sizeof(line), "# CAPTURE_END count=%lu crc32=%08lx\n",
                 static_cast<unsigned long>(captureDumpIndex),
                 static_cast<unsigned long>(~captureDumpCrc));
    size_t length = strlen(line);
    // Queue backpressure pauses capture production without waiting on IO.
    if (!tuningTransport.send(line, captureDumpSession)) return;
    if (captureDumpStage < 2) captureDumpStage++;
    else if (captureDumpIndex < ramCapture->count)
    {
        captureDumpCrc = balance::captureCrc32(captureDumpCrc, line, length);
        captureDumpIndex++;
    }
    else captureDumpActive = false;
}

bool readRegisters(uint8_t address, uint8_t firstRegister, uint8_t *data, size_t count)
{
    Wire.beginTransmission(address);
    Wire.write(firstRegister);
    if (Wire.endTransmission(false) != 0)
    {
        i2cErrors++;
        return false;
    }
    if (Wire.requestFrom(address, count) != count)
    {
        while (Wire.available()) Wire.read();
        i2cErrors++;
        return false;
    }
    for (size_t index = 0; index < count; index++) data[index] = Wire.read();
    return true;
}

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    if (Wire.endTransmission() != 0)
    {
        i2cErrors++;
        return false;
    }
    return true;
}

int16_t readSignedBigEndian(const uint8_t *bytes)
{
    return static_cast<int16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
}

// The library does not report short bulk reads. Read checked frames ourselves
// instead of allowing incomplete data to enter the filter or PID.
bool readImu(Vector3 &accel, Vector3 &gyro, float &temperatureC)
{
    uint8_t status;
    uint8_t data[14];
    if (!readRegisters(MPU_ADDRESS, 0x3A, &status, 1) || !(status & 0x01)) return false;
    if (!readRegisters(MPU_ADDRESS, 0x3B, data, sizeof(data))) return false;
    constexpr float ACCEL_G_PER_COUNT = 4.0f / 32768.0f;
    constexpr float GYRO_DPS_PER_COUNT = 500.0f / 32768.0f;
    accel = {readSignedBigEndian(data) * ACCEL_G_PER_COUNT,
             readSignedBigEndian(data + 2) * ACCEL_G_PER_COUNT,
             readSignedBigEndian(data + 4) * ACCEL_G_PER_COUNT};
    gyro = {readSignedBigEndian(data + 8) * GYRO_DPS_PER_COUNT,
            readSignedBigEndian(data + 10) * GYRO_DPS_PER_COUNT,
            readSignedBigEndian(data + 12) * GYRO_DPS_PER_COUNT};
    temperatureC = readSignedBigEndian(data + 6) / 333.87f + 21.0f;
    return accel.finite() && gyro.finite() && isfinite(temperatureC);
}

bool setupMagnetometer()
{
    uint8_t adjustment[3];
    if (!writeRegister(MAG_ADDRESS, 0x0A, 0x00)) return false;
    delay(10);
    if (!writeRegister(MAG_ADDRESS, 0x0A, 0x0F)) return false; // Fuse ROM access.
    delay(10);
    if (!readRegisters(MAG_ADDRESS, 0x10, adjustment, 3)) return false;
    magFactoryScale = {(adjustment[0] - 128) / 256.0f + 1,
                       (adjustment[1] - 128) / 256.0f + 1,
                       (adjustment[2] - 128) / 256.0f + 1};
    if (!writeRegister(MAG_ADDRESS, 0x0A, 0x00)) return false;
    delay(10);
    if (!writeRegister(MAG_ADDRESS, 0x0A, 0x16)) return false; // 16-bit, 100 Hz.
    delay(10);
    return true;
}

bool verifyImuConfiguration()
{
    uint8_t settings[5];
    // SMPLRT_DIV, CONFIG, GYRO_CONFIG, ACCEL_CONFIG, ACCEL_CONFIG2.
    return readRegisters(MPU_ADDRESS, 0x19, settings, sizeof(settings))
           && settings[0] == 1 && (settings[1] & 0x07) == 3
           && (settings[2] & 0x1B) == 0x08 && (settings[3] & 0x18) == 0x08
           && (settings[4] & 0x0F) == 3;
}

void updateMagnetometer(uint32_t nowUs)
{
    if (nowUs - lastMagPollUs < 10000) return;
    lastMagPollUs = nowUs;
    uint8_t status;
    uint8_t data[7];
    if (!readRegisters(MAG_ADDRESS, 0x02, &status, 1) || !(status & 0x01)) return;
    magAccepted = false;
    if (!readRegisters(MAG_ADDRESS, 0x03, data, sizeof(data)) || (data[6] & 0x08)) return;
    // AK8963 is little-endian; its X/Y axes are swapped and Z reversed vs MPU.
    float mx = static_cast<int16_t>((static_cast<uint16_t>(data[1]) << 8) | data[0])
               * (4912.0f / 32760.0f) * magFactoryScale.x;
    float my = static_cast<int16_t>((static_cast<uint16_t>(data[3]) << 8) | data[2])
               * (4912.0f / 32760.0f) * magFactoryScale.y;
    float mz = static_cast<int16_t>((static_cast<uint16_t>(data[5]) << 8) | data[4])
               * (4912.0f / 32760.0f) * magFactoryScale.z;
    float dt = lastMagCorrectionUs == 0 ? 0.01f
               : balance::clamp((nowUs - lastMagCorrectionUs) * 0.000001f, 0.001f, 0.05f);
    lastMagCorrectionUs = nowUs;
    magAccepted = attitude.updateMagneticHeading({my, mx, -mz}, dt);
    if (magAccepted) lastMagAcceptedUs = nowUs;
}

bool calibrateGyro()
{
    disarm("calibrating");
    calibrated = false;
    imuHealthy = false;
    uprightSinceUs = 0;
    message("# Lay the robot on its front or back on a flat surface; keep completely still for gyro calibration (~3 seconds).\n");
    Vector3 accelSum;
    Vector3 gyroSum;
    Vector3 gyroSquares;
    float accelNormSum = 0;
    float accelNormSquares = 0;
    uint32_t startMs = millis();
    unsigned int count = 0;
    delay(1000);
    while (count < 400 && millis() - startMs < 6000)
    {
        Vector3 accel;
        Vector3 gyro;
        float temperatureC;
        if (readImu(accel, gyro, temperatureC))
        {
            accelSum = accelSum + accel;
            gyroSum = gyroSum + gyro;
            gyroSquares = gyroSquares + Vector3{gyro.x * gyro.x, gyro.y * gyro.y, gyro.z * gyro.z};
            float norm = accel.norm();
            accelNormSum += norm;
            accelNormSquares += norm * norm;
            count++;
            attitude.temperatureC = temperatureC;
        }
        delay(5);
    }
    if (count != 400)
    {
        disarm("calibration_sensor_timeout");
        return false;
    }
    float scale = 1.0f / count;
    Vector3 meanAccel = accelSum * scale;
    Vector3 meanGyro = gyroSum * scale;
    Vector3 variance = gyroSquares * scale - Vector3{meanGyro.x * meanGyro.x,
                                                    meanGyro.y * meanGyro.y,
                                                    meanGyro.z * meanGyro.z};
    float accelMean = accelNormSum * scale;
    float accelVariance = accelNormSquares * scale - accelMean * accelMean;
    bool excessiveBias = meanGyro.norm() > 5;
    bool gyroMoving = variance.x > 0.25f || variance.y > 0.25f || variance.z > 0.25f;
    bool accelMoving = accelVariance > 0.0004f;
    bool gravityInvalid = fabsf(accelMean - 1) > 0.15f;
    message("# Calibration gyro mean dps: %.3f,%.3f,%.3f; std dps: %.3f,%.3f,%.3f (max std 0.500)\n",
            meanGyro.x, meanGyro.y, meanGyro.z, sqrtf(fmaxf(0, variance.x)),
            sqrtf(fmaxf(0, variance.y)), sqrtf(fmaxf(0, variance.z)));
    message("# Calibration accel norm: %.4f g; norm std: %.4f g (max 0.0200); pose ax/ay/az %.4f,%.4f,%.4f g\n",
            accelMean, sqrtf(fmaxf(0, accelVariance)), meanAccel.x, meanAccel.y, meanAccel.z);
    if (excessiveBias || gyroMoving || accelMoving || gravityInvalid)
    {
        disarm("calibration_moved_or_invalid_gravity");
        if (excessiveBias) message("# Reject: mean gyro magnitude exceeds 5 dps (movement or excessive bias).\n");
        if (gyroMoving) message("# Reject: gyro variation exceeds 0.5 dps on at least one axis.\n");
        if (accelMoving) message("# Reject: acceleration magnitude variation exceeds 0.02 g.\n");
        if (gravityInvalid) message("# Reject: average acceleration magnitude is outside 0.85..1.15 g.\n");
        message("# Lay the robot still on a flat surface and retry 'calibrate'; motors remain disarmed.\n");
        return false;
    }
    gyroBiasDps = meanGyro;
    attitude.reset(meanAccel);
    accelerationG = meanAccel;
    measuredGyroDps = {};
    lastSampleUs = micros();
    lastPollUs = lastSampleUs;
    lastMagAcceptedUs = 0;
    magAccepted = false;
    calibrated = true;
    imuHealthy = true;
    pid.targetDeg = 0;
    velocity.targetMps = 0;
    pid.reset();
    disarm("waiting_for_upright");
    startupArming.prepare(commandSession);
    message("# Gyro bias dps: %.4f,%.4f,%.4f; configured upright Z sign %.0f. Target 0 deg.\n",
            gyroBiasDps.x, gyroBiasDps.y, gyroBiasDps.z, UPRIGHT_Z_SIGN);
    message("# Calibration complete. Stand upright and hold still 0.5 s to arm automatically; repeat after a fall. 'stop' cancels.\n");
    return true;
}

void printStatus()
{
    message("# velocity=%d vtarget=%.4f vkp=%.3f vki=%.3f vmax=%.2f vslew=%.2f velocity_est_m_s=%.4f velocity_offset_deg=%.3f effective_target_deg=%.3f velocity_limited=%d\n",
            velocity.enabled, velocity.targetMps, velocity.kp, velocity.ki, velocity.maxLeanDeg,
            velocity.slewDegS, velocity.estimatedMps, velocity.offsetDeg,
            pid.effectiveTargetDeg, velocity.limited);
    message("# auto_arm_pending=%d auto_arm_session=%lu upright_z_sign=%.0f\n",
            startupArming.pending(), static_cast<unsigned long>(startupArming.owner()), UPRIGHT_Z_SIGN);
    message("# heap_free_bytes=%lu heap_min_bytes=%lu\n",
            static_cast<unsigned long>(ESP.getFreeHeap()), static_cast<unsigned long>(ESP.getMinFreeHeap()));
    message("# timing_runs=%lu control_max_us=%lu interval_min_us=%lu interval_max_us=%lu overruns=%lu missed=%lu bluetooth_state=%d wireless_session=%lu armed_session=%lu\n",
            static_cast<unsigned long>(controlRuns), static_cast<unsigned long>(controlMaxUs),
            static_cast<unsigned long>(controlRuns ? controlMinIntervalUs : 0),
            static_cast<unsigned long>(controlMaxIntervalUs), static_cast<unsigned long>(controlOverruns),
            static_cast<unsigned long>(missedPeriods), tuningTransport.radioState(),
            static_cast<unsigned long>(tuningTransport.lease.current()), static_cast<unsigned long>(armedSession));
    message("# capture_enabled=%d capture_frozen=%d capture_count=%lu capture_capacity=%lu capture_overwritten=%lu capture_reason=%s\n",
            ramCapture->enabled, ramCapture->frozen, static_cast<unsigned long>(ramCapture->count),
            static_cast<unsigned long>(ramCapture->getCapacity()),
            static_cast<unsigned long>(ramCapture->overwritten), captureReason);
    message("# state=%s calibrated=%d kp=%.3f ki=%.3f kd=%.3f target=%.2f limit=%d accel=%.0f sign=%d tau=%.3f rate_hz=%.1f\n",
            armed ? "armed" : stateReason, calibrated, pid.kp, pid.ki, pid.kd, pid.targetDeg,
            userRateLimitStepsS, pid.maxAccelerationStepsS2, driveSign, attitude.fusionTauS,
            attitude.rateCutoffHz);
    message("# wheel_diameter_mm=%.1f full_steps_rev=%d microsteps=%d speed_cap=%s pulse_ceiling_steps_s=%d effective_limit_steps_s=%.0f cmd_m_s=%.4f fall_latched=%d enable_wired=%d\n",
            WHEEL_DIAMETER_MM, MOTOR_FULL_STEPS_PER_REV, MOTOR_MICROSTEPS,
            userRateLimitStepsS == 0 ? "off" : "on", MAX_STEP_RATE_STEPS_S,
            pid.maxRateStepsS, WHEEL_KINEMATICS.speedFromPulseRate(commandedStepsS),
            fallProtection.latched, MOTOR_ENABLE_PIN >= 0);
}

void printHelp()
{
    message("# Commands (newline): arm | stop | zero | calibrate | status | header | help | log 0/1 | capture 0/1 | capture clear | dump\n");
    message("# Startup: calibrate lying still; target 0; auto-arm/rearm after upright/still 0.5 s. 'stop' cancels.\n");
    message("# Velocity: velocity 0/1 (disarmed) | vtarget 0 (m/s) | vkp 4.5 | vki 0 | vmax 5 (deg) | vslew 2 (deg/s)\n");
    message("# Extra: timing reset | bluetooth 0/1 (USB, disarmed)\n");
    message("# Settings: kp 50 | ki 0 | kd 12 | target 0 | limit 0..%d | accel 30000 | sign 1/-1 | tau 0.5 | rate_hz 30\n",
            MAX_STEP_RATE_STEPS_S);
    message("# limit 0 disables the optional speed cap (default). Pulse-generator ceiling remains. Hold upright/still 0.5 s before arm. Settings are RAM only.\n");
}

void startBalancing(uint32_t session, bool automatic)
{
    startupArming.cancel();
    if (ramCapture->enabled)
    {
        ramCapture->clear();
        captureReason = "none";
    }
    pid.reset();
    resetVelocity();
    portENTER_CRITICAL(&motorMux);
    timerTimedOut = false;
    portEXIT_CRITICAL(&motorMux);
    commandMotors(0);
    fallProtection.latched = false; // Explicit arm or one-shot successful calibration authorization.
    if (MOTOR_ENABLE_PIN >= 0) digitalWrite(MOTOR_ENABLE_PIN, LOW);
    armedSession = session;
    armed = true;
    portENTER_CRITICAL(&motorMux);
    motorOutputEnabled = true;
    portEXIT_CRITICAL(&motorMux);
    stateReason = "armed";
    if (automatic) message("# ARMED automatically: upright at target %.2f deg\n", pid.targetDeg);
    else message("# ARMED\n");
}

void handleCommand(char *line)
{
    char *saved = nullptr;
    char *command = strtok_r(line, " \t", &saved);
    if (!command) return;
    char *argument = strtok_r(nullptr, " \t", &saved);
    char *extra = strtok_r(nullptr, " \t", &saved);
    if (extra)
    {
        message("# ERROR: too many arguments\n");
        return;
    }
    if (strcmp(command, "timing") == 0 && argument && strcmp(argument, "reset") == 0)
    {
        if (armed) message("# ERROR: send 'stop' before resetting timing\n");
        else
        {
            controlRuns = controlMaxUs = controlMaxIntervalUs = controlOverruns = missedPeriods = 0;
            controlMinIntervalUs = UINT32_MAX;
            printStatus();
        }
        return;
    }
    if (captureDumpActive)
    {
        if (strcmp(command, "stop") == 0 && !argument) disarm("user_stop");
        else message("# ERROR: capture download in progress; wait for CAPTURE_END\n");
        return;
    }
    if (strcmp(command, "capture") == 0 && argument && strcmp(argument, "clear") == 0)
    {
        if (armed) message("# ERROR: send 'stop' before clearing capture\n");
        else
        {
            ramCapture->clear();
            captureReason = "none";
            printStatus();
        }
        return;
    }
    if (!argument)
    {
        if (strcmp(command, "dump") == 0) beginCaptureDump();
        else if (strcmp(command, "stop") == 0) disarm("user_stop");
        else if (strcmp(command, "status") == 0) printStatus();
        else if (strcmp(command, "help") == 0) printHelp();
        else if (strcmp(command, "header") == 0) message("%s", TELEMETRY_HEADER);
        else if (strcmp(command, "calibrate") == 0)
        {
            if (armed) message("# ERROR: send 'stop' before calibration\n");
            else calibrateGyro();
        }
        else if (strcmp(command, "zero") == 0)
        {
            if (armed || !calibrated || !imuHealthy || micros() - lastSampleUs > SENSOR_TIMEOUT_US
                || fabsf(attitude.tiltDeg) > 10 || attitude.gyroDps.norm() > 3)
            {
                message("# ERROR: zero requires fresh data, disarmed, stationary, within 10 deg upright\n");
            }
            else
            {
                startupArming.cancel();
                pid.targetDeg = attitude.tiltDeg;
                pid.reset();
                uprightSinceUs = 0;
                printStatus();
            }
        }
        else if (strcmp(command, "arm") == 0)
        {
            uint32_t nowUs = micros();
            if (commandSession && !tuningTransport.lease.fresh(commandSession, millis()))
            {
                message("# Cannot arm: wireless heartbeat expired\n");
            }
            else if (!calibrated)
            {
                message("# Cannot arm: no valid gyro calibration. Lay still on a flat surface and send 'calibrate'.\n");
            }
            else if (!imuHealthy || nowUs - lastSampleUs > SENSOR_TIMEOUT_US)
            {
                message("# Cannot arm: IMU data unhealthy or stale (age %lu ms). Check sensor updates. Calibration is retained.\n",
                        static_cast<unsigned long>((nowUs - lastSampleUs) / 1000));
            }
            else if (fabsf(attitude.tiltDeg - pid.targetDeg) > ARM_ANGLE_DEG
                     || !fallProtection.uprightForArming(attitude.gravity, accelerationG, UPRIGHT_Z_SIGN,
                                                         pid.targetDeg, ARM_ANGLE_DEG))
            {
                float targetRad = pid.targetDeg * balance::DEG_TO_RAD_F;
                Vector3 targetGravity{sinf(targetRad), 0, UPRIGHT_Z_SIGN * cosf(targetRad)};
                float filteredErrorDeg = acosf(balance::clamp(attitude.gravity.normalized().dot(targetGravity), -1, 1))
                                         * balance::RAD_TO_DEG_F;
                float rawErrorDeg = acosf(balance::clamp(accelerationG.normalized().dot(targetGravity), -1, 1))
                                    * balance::RAD_TO_DEG_F;
                message("# Cannot arm: outside upright window. Tilt %.2f deg, target %.2f; pose errors filtered/raw %.2f/%.2f deg (max %.1f), accel %.3f g (required 0.85..1.15). Calibration is retained.\n",
                        attitude.tiltDeg, pid.targetDeg, filteredErrorDeg, rawErrorDeg, ARM_ANGLE_DEG,
                        accelerationG.norm());
            }
            else if (attitude.gyroDps.norm() > 10)
            {
                message("# Cannot arm: still moving (gyro %.2f dps, max 10). Hold upright and still; calibration is retained.\n",
                        attitude.gyroDps.norm());
            }
            else if (uprightSinceUs == 0 || nowUs - uprightSinceUs < UPRIGHT_HOLD_US)
            {
                uint32_t heldMs = uprightSinceUs == 0 ? 0 : (nowUs - uprightSinceUs) / 1000;
                message("# Cannot arm: hold upright/still for 0.5 s continuously (held %lu ms). Calibration is retained.\n",
                        static_cast<unsigned long>(heldMs));
            }
            else if (!armed)
            {
                startBalancing(commandSession, false);
            }
        }
        else message("# ERROR: unknown command or missing value; send 'help'\n");
        return;
    }
    char *end;
    float value = strtof(argument, &end);
    if (end == argument || *end != '\0' || !isfinite(value))
    {
        message("# ERROR: expected a finite number\n");
        return;
    }
    bool accepted = true;
    if (strcmp(command, "kp") == 0 && value >= 0 && value <= 50000) pid.kp = value;
    else if (strcmp(command, "ki") == 0 && value >= 0 && value <= 20000) { pid.ki = value; pid.iTerm = 0; }
    else if (strcmp(command, "kd") == 0 && value >= 0 && value <= 5000) pid.kd = value;
    else if (strcmp(command, "target") == 0 && fabsf(value) <= 10)
    {
        startupArming.cancel();
        pid.targetDeg = value;
        uprightSinceUs = 0;
    }
    else if (strcmp(command, "velocity") == 0 && (value == 0 || value == 1))
    {
        if (armed) { message("# ERROR: send 'stop' before changing velocity mode\n"); return; }
        velocity.enabled = value == 1;
        resetVelocity();
    }
    else if (strcmp(command, "vtarget") == 0 && fabsf(value) <= 0.3f) velocity.targetMps = value;
    else if (strcmp(command, "vkp") == 0 && value >= 0 && value <= 30) velocity.kp = value;
    else if (strcmp(command, "vki") == 0 && value >= 0 && value <= 10) { velocity.ki = value; velocity.iTerm = 0; }
    else if (strcmp(command, "vmax") == 0 && value >= 0 && value <= 5) velocity.maxLeanDeg = value;
    else if (strcmp(command, "vslew") == 0 && value >= 0.1f && value <= 10) velocity.slewDegS = value;
    else if (strcmp(command, "limit") == 0 && value >= 0 && value <= MAX_STEP_RATE_STEPS_S
             && floorf(value) == value)
    {
        // Changing limits while running could violate the new limit during a ramp.
        if (armed) { message("# ERROR: send 'stop' before changing limit\n"); return; }
        userRateLimitStepsS = static_cast<int>(value);
        pid.maxRateStepsS = userRateLimitStepsS == 0 ? MAX_STEP_RATE_STEPS_S : userRateLimitStepsS;
        pid.reset();
    }
    else if (strcmp(command, "accel") == 0 && value >= 1000 && value <= 200000) pid.maxAccelerationStepsS2 = value;
    else if (strcmp(command, "tau") == 0 && value >= 0.05f && value <= 5) attitude.fusionTauS = value;
    else if (strcmp(command, "rate_hz") == 0 && value >= 5 && value <= 80) attitude.rateCutoffHz = value;
    else if (strcmp(command, "sign") == 0 && (value == 1 || value == -1))
    {
        if (armed) { message("# ERROR: send 'stop' before changing sign\n"); return; }
        driveSign = static_cast<int>(value);
    }
    else if (strcmp(command, "capture") == 0 && (value == 0 || value == 1))
    {
        if (armed && ramCapture->enabled != (value == 1))
        {
            message("# ERROR: send 'stop' before changing capture\n");
            return;
        }
        // Repeated subscription after startup must not erase a frozen attempt.
        ramCapture->enabled = value == 1;
    }
    else if (strcmp(command, "bluetooth") == 0 && (value == 0 || value == 1))
    {
        if (armed || commandSession) { message("# ERROR: bluetooth changes require USB and disarmed motors\n"); return; }
        tuningTransport.setBluetooth(value == 1);
    }
    else if (strcmp(command, "log") == 0 && (value == 0 || value == 1))
    {
        loggingEnabled = value == 1;
        if (loggingEnabled) message("%s", TELEMETRY_HEADER);
    }
    else accepted = false;
    if (accepted) printStatus();
    else message("# ERROR: unknown setting or value outside allowed range; see tuning notes\n");
}

void readCommands()
{
    TuningCommand command;
    // One queued command per control cycle; all mutable robot state has one owner.
    if (tuningTransport.next(command) && tuningTransport.valid(command, millis()))
    {
        commandSession = command.session;
        handleCommand(command.line);
    }
}

void updateControl()
{
    uint32_t nowUs = micros();
    if ((armed || startupArming.pending()) && nowUs - lastSampleUs > SENSOR_TIMEOUT_US) disarm("sensor_timeout");
    uint32_t pollElapsedUs = nowUs - lastPollUs;
    if (pollElapsedUs >= 2 * CONTROL_INTERVAL_US)
        missedPeriods += pollElapsedUs / CONTROL_INTERVAL_US - 1;
    controlMinIntervalUs = min(controlMinIntervalUs, pollElapsedUs);
    controlMaxIntervalUs = max(controlMaxIntervalUs, pollElapsedUs);
    controlRuns++;
    lastPollUs = nowUs;
    Vector3 accel;
    Vector3 gyro;
    float temperatureC;
    uint32_t errorsBefore = i2cErrors;
    if (!readImu(accel, gyro, temperatureC))
    {
        imuHealthy = false;
        uprightSinceUs = 0;
        if ((armed || startupArming.pending()) && i2cErrors != errorsBefore) disarm("imu_read_error");
        return;
    }
    nowUs = micros();
    sampleDtUs = nowUs - lastSampleUs;
    lastSampleUs = nowUs;
    accelerationG = accel;
    measuredGyroDps = gyro - gyroBiasDps;
    attitude.temperatureC = temperatureC;
    // Raw diagnostics must remain meaningful even when calibration failed and
    // the fused estimate/PID are deliberately not running.
    attitude.accelNormG = accel.norm();
    attitude.accelTiltDeg = atan2f(accel.x, hypotf(accel.y, accel.z)) * balance::RAD_TO_DEG_F;
    if (accel.norm() < 0.1f || fabsf(accel.x) > 3.9f || fabsf(accel.y) > 3.9f || fabsf(accel.z) > 3.9f
        || fabsf(gyro.x) > 490 || fabsf(gyro.y) > 490 || fabsf(gyro.z) > 490)
    {
        imuHealthy = false;
        disarm("imu_range_or_freefall");
        return;
    }
    if (!calibrated) return;
    imuHealthy = true;
    if (sampleDtUs > MAX_CONTROL_GAP_US)
    {
        uprightSinceUs = 0;
        if (armed || startupArming.pending()) disarm("control_timing_gap");
        attitude.reset(accel);
        return;
    }
    float dt = sampleDtUs * 0.000001f;
    attitude.update(accel, measuredGyroDps, dt);
    updateMagnetometer(nowUs);
    if (!isfinite(attitude.tiltDeg) || !isfinite(attitude.tiltRateDps))
    {
        calibrated = false;
        disarm("invalid_attitude_recalibrate");
        return;
    }
    bool upright = fallProtection.uprightForArming(attitude.gravity, accelerationG, UPRIGHT_Z_SIGN,
                                                  pid.targetDeg, ARM_ANGLE_DEG)
                   && attitude.gyroDps.norm() <= 10;
    if (!upright) uprightSinceUs = 0;
    else if (uprightSinceUs == 0) uprightSinceUs = nowUs;
    if (armed && fallProtection.update(attitude.gravity, accelerationG, UPRIGHT_Z_SIGN, pid.targetDeg))
    {
        disarm("fallen");
    }
    if (armed)
    {
        portENTER_CRITICAL(&motorMux);
        uint32_t forward = forwardPulses;
        uint32_t reverse = reversePulses;
        portEXIT_CRITICAL(&motorMux);
        velocity.update(forward, reverse, nowUs, driveSign, WHEEL_KINEMATICS, pid.targetDeg,
                        pid.saturated || pid.accelerationLimited);
        float output = pid.update(attitude.tiltDeg, attitude.tiltRateDps, dt, velocity.offsetDeg);
        if (!isfinite(output)) disarm("invalid_pid");
        else commandMotors(static_cast<int>(lroundf(output)) * driveSign);
    }
    recordCapture();
}

void logTelemetry()
{
    uint32_t nowMs = millis();
    if (!loggingEnabled || nowMs - lastLogMs < LOG_INTERVAL_MS) return;
    lastLogMs = nowMs;
    bool magHealthy = magAccepted && micros() - lastMagAcceptedUs < 250000;
    message("%lu,%s,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.2f,%.1f,%.1f,%d,%.1f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%lu,%lu,%lu,%lu,%.2f,%.2f,%.2f,%.4f,%d,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n",
            static_cast<unsigned long>(nowMs), armed ? "armed" : stateReason,
            attitude.tiltDeg, attitude.accelTiltDeg, attitude.tiltRateDps,
            accelerationG.x, accelerationG.y, accelerationG.z,
            measuredGyroDps.x, measuredGyroDps.y, measuredGyroDps.z,
            attitude.accelNormG, attitude.accelTrust, attitude.headingDeg, attitude.magNormUt,
            magHealthy, attitude.temperatureC, pid.effectiveTargetDeg, pid.errorDeg,
            pid.pTerm, pid.iTerm, pid.dTerm, pid.rawAccelerationStepsS2, pid.appliedAccelerationStepsS2, commandedStepsS,
            pid.saturated, pid.accelerationLimited, static_cast<unsigned long>(sampleDtUs),
            static_cast<unsigned long>(missedPeriods), static_cast<unsigned long>(i2cErrors),
            static_cast<unsigned long>(droppedLogs), pid.kp, pid.ki, pid.kd,
            WHEEL_KINEMATICS.speedFromPulseRate(commandedStepsS), fallProtection.latched,
            velocity.estimatedMps, velocity.targetMps, pid.targetDeg, pid.effectiveTargetDeg,
            velocity.offsetDeg, velocity.pTerm, velocity.iTerm, velocity.limited);
}

void setupRobot()
{
    pid.maxRateStepsS = MAX_STEP_RATE_STEPS_S;
    fallProtection.fallAngleDeg = FALL_ANGLE_DEG;
    if (MOTOR_ENABLE_PIN >= 0)
    {
        pinMode(MOTOR_ENABLE_PIN, OUTPUT);
        digitalWrite(MOTOR_ENABLE_PIN, HIGH); // nENBL is active-low.
    }
    pinMode(STEP_1, OUTPUT);
    pinMode(DIR_1, OUTPUT);
    pinMode(STEP_2, OUTPUT);
    pinMode(DIR_2, OUTPUT);
    digitalWrite(STEP_1, LOW);
    digitalWrite(STEP_2, LOW);
    digitalWrite(DIR_1, LOW);
    digitalWrite(DIR_2, LOW);
    stepTimer = timerBegin(1000000);
    if (!stepTimer)
    {
        message("# FATAL: motor timer unavailable\n");
        while (true) delay(1000);
    }
    timerAttachInterrupt(stepTimer, &stepInterrupt);
    timerAlarm(stepTimer, 1000000 / STEP_TICK_HZ, true, 0);
    Wire.begin(SDA_PIN, SCL_PIN, 400000);
    Wire.setTimeOut(5);
    delay(1000);
    MPU9250Setting settings;
    settings.accel_fs_sel = ACCEL_FS_SEL::A4G;
    settings.gyro_fs_sel = GYRO_FS_SEL::G500DPS;
    settings.fifo_sample_rate = FIFO_SAMPLE_RATE::SMPL_500HZ;
    settings.gyro_dlpf_cfg = GYRO_DLPF_CFG::DLPF_41HZ;
    settings.accel_dlpf_cfg = ACCEL_DLPF_CFG::DLPF_45HZ;
    if (!mpu.setup(MPU_ADDRESS, settings) || !verifyImuConfiguration() || !setupMagnetometer())
    {
        message("# FATAL: MPU9250/AK8963 setup failed; check power, SDA D21, SCL D23, address 0x68\n");
        while (true) delay(1000);
    }
    ramCapture->enabled = true;
    calibrateGyro();
    printHelp();
    printStatus();
    message("# RAM capture is enabled. Live measurements are off; the PC recorder downloads capture on quit.\n");
}

void controlTask(void *)
{
    // Initialize Wire and the motor timer on the control core too. No other task
    // accesses sensors, PID, capture data, arming state or motor configuration.
    setupRobot();
    TickType_t wake = xTaskGetTickCount();
    lastPollUs = micros();
    for (;;)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
        uint32_t startedUs = micros();
        bool watchdogExpired;
        portENTER_CRITICAL(&motorMux);
        watchdogExpired = timerTimedOut;
        portEXIT_CRITICAL(&motorMux);
        if (armed && watchdogExpired) disarm("step_watchdog");
        if (tuningTransport.takeStop()) disarm("user_stop");
        if (armed && armedSession && !tuningTransport.lease.fresh(armedSession, millis()))
            disarm("wireless_lost");
        if (captureDumpActive && captureDumpSession
            && !tuningTransport.lease.fresh(captureDumpSession, millis()))
            captureDumpActive = false; // Frozen data retained for a new explicit dump.
        uint32_t session = tuningTransport.lease.current();
        bool wasPending = startupArming.pending();
        startupArming.observeLink(session, tuningTransport.lease.fresh(session, millis()));
        if (wasPending && !startupArming.pending()) disarm("wireless_lost_before_arm");
        updateControl();
        bool wasCalibrated = calibrated;
        uint32_t beforeCommandsUs = micros();
        readCommands();
        // A stop can arrive while a disarmed calibration command is running.
        if (tuningTransport.takeStop()) disarm("user_stop");
        uint32_t autoSession = startupArming.owner();
        bool autoSafe = calibrated && imuHealthy && !armed && !captureDumpActive
                        && micros() - lastSampleUs <= SENSOR_TIMEOUT_US
                        && (autoSession == 0 || tuningTransport.lease.fresh(autoSession, millis()))
                        && fallProtection.uprightForArming(attitude.gravity, accelerationG, UPRIGHT_Z_SIGN, pid.targetDeg, ARM_ANGLE_DEG)
                        && attitude.gyroDps.norm() <= 10;
        if (startupArming.consumeIfReady(autoSafe, uprightSinceUs, micros(), UPRIGHT_HOLD_US))
            startBalancing(autoSession, true);
        if (captureDumpActive) sendCaptureDump();
        else logTelemetry();
        // Calibration intentionally takes seconds, but only while disarmed.
        // Resynchronise after it rather than running catch-up control cycles.
        if (micros() - beforeCommandsUs > 100000 || wasCalibrated != calibrated)
        {
            wake = xTaskGetTickCount();
            lastPollUs = micros();
        }
        else
        {
            uint32_t elapsedUs = micros() - startedUs;
            // Report the full cycle including bounded command/output work.
            controlMaxUs = max(controlMaxUs, elapsedUs);
            if (elapsedUs >= CONTROL_INTERVAL_US) controlOverruns++;
        }
        // Avoid catch-up bursts if any cycle exceeds its budget.
        if (xTaskGetTickCount() - wake >= pdMS_TO_TICKS(5)) wake = xTaskGetTickCount();
    }
}

void setup()
{
    Serial.setTxBufferSize(2048);
    Serial.begin(115200);
    // Keep STEP low throughout radio startup, including failure paths.
    pinMode(STEP_1, OUTPUT);
    pinMode(STEP_2, OUTPUT);
    digitalWrite(STEP_1, LOW);
    digitalWrite(STEP_2, LOW);
    if (MOTOR_ENABLE_PIN >= 0)
    {
        pinMode(MOTOR_ENABLE_PIN, OUTPUT);
        digitalWrite(MOTOR_ENABLE_PIN, HIGH);
    }
    // Start the complete Bluetooth stack before making the large optional
    // capture allocation. Some Bluedroid startup paths dereference failed
    // allocations instead of returning a clean out-of-memory error.
    if (!tuningTransport.begin())
    {
        Serial.println("# FATAL: cannot start transport; motors not started");
        while (true) delay(1000);
    }
    constexpr uint32_t heapCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    size_t capacity = balance::captureCapacityForHeap(
        heap_caps_get_free_size(heapCaps), heap_caps_get_largest_free_block(heapCaps),
        CAPTURE_HEAP_RESERVE_BYTES, MAX_CAPTURE_CAPACITY);
    // A fragmented heap may reject an allocation near its largest block size.
    // Fall back to a smaller ring rather than consuming the radio's reserve.
    while (capacity >= 100 && !captureStorage)
    {
        captureStorage = static_cast<balance::CaptureSample *>(
            heap_caps_calloc(capacity, sizeof(balance::CaptureSample), heapCaps));
        if (!captureStorage) capacity /= 2;
    }
    if (captureStorage) ramCapture = new (std::nothrow) balance::CaptureRing(captureStorage, capacity);
    if (!ramCapture
        || xTaskCreatePinnedToCore(controlTask, "balance", 8192, nullptr, 4, nullptr, 1) != pdPASS)
    {
        tuningTransport.send("# FATAL: insufficient internal RAM for capture/control; motors not started\n", 0);
        while (true) delay(1000);
    }
    char announcement[160];
    snprintf(announcement, sizeof(announcement),
             "# RAM capture: %lu samples (~%.2f seconds); heap reserve %lu bytes\n",
             static_cast<unsigned long>(capacity), capacity / 200.0,
             static_cast<unsigned long>(CAPTURE_HEAP_RESERVE_BYTES));
    tuningTransport.send(announcement, 0);
}

void loop()
{
    delay(1000); // Arduino's idle loop does no robot or networking work.
}
