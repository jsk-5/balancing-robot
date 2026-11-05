#include <Arduino.h>
#include <Wire.h>
#include <MPU9250.h>
#include <BalanceController.h>
#include <RamCapture.h>
#include <soc/gpio_struct.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
const char TELEMETRY_HEADER[] = "ms,state,tilt_deg,acc_tilt_deg,rate_dps,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,acc_norm_g,acc_trust,heading_deg,mag_uT,mag_ok,temp_C,target_deg,error_deg,P,I,D,raw_accel_steps_s2,applied_accel_steps_s2,cmd_steps_s,saturated,accel_limited,dt_us,missed,i2c_errors,dropped_logs,kp,ki,kd,cmd_m_s,fall_latched\n";

// 96,000 bytes: 2,000 samples, approximately 10 seconds at nominal 200 Hz.
constexpr size_t CAPTURE_CAPACITY = 2000;
balance::RamCapture<CAPTURE_CAPACITY> ramCapture;
const char CAPTURE_HEADER[] = "capture_us,dt_us,tilt_deg,rate_dps,target_deg,P,I,D,raw_accel_steps_s2,applied_accel_steps_s2,cmd_steps_s,flags\n";
const char *captureReason = "none";
bool captureDumpActive = false;
size_t captureDumpIndex = 0;
uint8_t captureDumpStage = 0;
uint32_t captureDumpCrc = 0xffffffff;

MPU9250 mpu;
balance::AttitudeFilter attitude;
balance::PidController pid;
balance::FallProtection fallProtection;
Vector3 gyroBiasDps;
Vector3 accelerationG;
Vector3 measuredGyroDps;
Vector3 magFactoryScale{1, 1, 1};
float uprightZSign = 1;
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

// Skip messages rather than waiting for serial output during control.
void message(const char *format, ...) __attribute__((format(printf, 1, 2)));
void message(const char *format, ...)
{
    char line[512];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    size_t length = strlen(line);
    if (Serial.availableForWrite() >= static_cast<int>(length))
    {
        Serial.write(reinterpret_cast<const uint8_t *>(line), length);
    }
    else
    {
        droppedLogs++;
    }
}

void recordCapture(bool terminal = false)
{
    uint32_t flags = 0;
    if (armed) flags |= balance::CAPTURE_ARMED;
    if (pid.saturated) flags |= balance::CAPTURE_SPEED_LIMITED;
    if (pid.accelerationLimited) flags |= balance::CAPTURE_ACCEL_LIMITED;
    if (fallProtection.latched) flags |= balance::CAPTURE_FALL_LATCHED;
    if (terminal) flags |= balance::CAPTURE_TERMINAL;
    ramCapture.push({micros(), sampleDtUs, attitude.tiltDeg, attitude.tiltRateDps,
                     pid.targetDeg, pid.pTerm, pid.iTerm, pid.dTerm,
                     pid.rawAccelerationStepsS2, pid.appliedAccelerationStepsS2,
                     commandedStepsS, flags});
}

void disarm(const char *reason)
{
    bool wasArmed = armed;
    bool changed = armed || strcmp(stateReason, reason) != 0;
    armed = false;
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
    if (wasArmed && ramCapture.enabled && !ramCapture.frozen)
    {
        recordCapture(true);
        ramCapture.frozen = true;
        captureReason = reason;
    }
    commandMotors(0);
    pid.reset();
    stateReason = reason;
    if (changed) message("# DISARMED: %s\n", reason);
}

void beginCaptureDump()
{
    disarm("capture_dump");
    loggingEnabled = false;
    if (!ramCapture.frozen) captureReason = "capture_dump";
    ramCapture.frozen = true;
    captureDumpIndex = 0;
    captureDumpStage = 0;
    captureDumpCrc = 0xffffffff;
    captureDumpActive = true;
}

void sendCaptureDump()
{
    if (!captureDumpActive) return;
    char line[512];
    if (captureDumpStage == 0)
        snprintf(line, sizeof(line), "# CAPTURE_BEGIN version=1 count=%lu overwritten=%lu reason=%s\n",
                 static_cast<unsigned long>(ramCapture.count),
                 static_cast<unsigned long>(ramCapture.overwritten), captureReason);
    else if (captureDumpStage == 1)
        snprintf(line, sizeof(line), "%s", CAPTURE_HEADER);
    else if (captureDumpIndex < ramCapture.count)
    {
        const balance::CaptureSample &sample = ramCapture.at(captureDumpIndex);
        snprintf(line, sizeof(line), "%lu,%lu,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%ld,%lu\n",
                 static_cast<unsigned long>(sample.timeUs), static_cast<unsigned long>(sample.dtUs),
                 sample.tiltDeg, sample.rateDps, sample.targetDeg,
                 sample.pTerm, sample.iTerm, sample.dTerm,
                 sample.rawAccelerationStepsS2, sample.appliedAccelerationStepsS2,
                 static_cast<long>(sample.commandStepsS), static_cast<unsigned long>(sample.flags));
    }
    else
        snprintf(line, sizeof(line), "# CAPTURE_END count=%lu crc32=%08lx\n",
                 static_cast<unsigned long>(captureDumpIndex),
                 static_cast<unsigned long>(~captureDumpCrc));
    size_t length = strlen(line);
    // Backpressure pauses the download, never drops a capture row. Continue
    // servicing the sensor and serial commands while the motors remain stopped.
    if (Serial.availableForWrite() < static_cast<int>(length)) return;
    Serial.write(reinterpret_cast<const uint8_t *>(line), length);
    if (captureDumpStage < 2) captureDumpStage++;
    else if (captureDumpIndex < ramCapture.count)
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
    message("# Hold the robot upright and completely still for gyro calibration (~3 seconds).\n");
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
    float uprightAlignment = fabsf(meanAccel.normalized().z);
    bool excessiveBias = meanGyro.norm() > 5;
    bool gyroMoving = variance.x > 0.25f || variance.y > 0.25f || variance.z > 0.25f;
    bool accelMoving = accelVariance > 0.0004f;
    bool gravityInvalid = fabsf(accelMean - 1) > 0.15f;
    bool notUpright = uprightAlignment < 0.95f;
    message("# Calibration gyro mean dps: %.3f,%.3f,%.3f; std dps: %.3f,%.3f,%.3f (max std 0.500)\n",
            meanGyro.x, meanGyro.y, meanGyro.z, sqrtf(fmaxf(0, variance.x)),
            sqrtf(fmaxf(0, variance.y)), sqrtf(fmaxf(0, variance.z)));
    message("# Calibration accel norm: %.4f g; norm std: %.4f g (max 0.0200); upright Z: %.4f (min 0.9500)\n",
            accelMean, sqrtf(fmaxf(0, accelVariance)), uprightAlignment);
    if (excessiveBias || gyroMoving || accelMoving || gravityInvalid || notUpright)
    {
        disarm("calibration_moved_or_not_upright");
        if (excessiveBias) message("# Reject: mean gyro magnitude exceeds 5 dps (movement or excessive bias).\n");
        if (gyroMoving) message("# Reject: gyro variation exceeds 0.5 dps on at least one axis.\n");
        if (accelMoving) message("# Reject: acceleration magnitude variation exceeds 0.02 g.\n");
        if (gravityInvalid) message("# Reject: average acceleration magnitude is outside 0.85..1.15 g.\n");
        if (notUpright) message("# Reject: sensor Z is more than about 18 degrees from vertical.\n");
        message("# Support the robot firmly upright and retry 'calibrate'; motors remain disarmed.\n");
        return false;
    }
    gyroBiasDps = meanGyro;
    uprightZSign = meanAccel.z >= 0 ? 1 : -1;
    attitude.reset(meanAccel);
    accelerationG = meanAccel;
    measuredGyroDps = {};
    lastSampleUs = micros();
    lastPollUs = lastSampleUs;
    lastMagAcceptedUs = 0;
    magAccepted = false;
    calibrated = true;
    imuHealthy = true;
    disarm("ready");
    message("# Gyro bias dps: %.4f,%.4f,%.4f; upright Z sign %.0f. Send 'zero' then 'arm'.\n",
            gyroBiasDps.x, gyroBiasDps.y, gyroBiasDps.z, uprightZSign);
    return true;
}

void printStatus()
{
    message("# capture_enabled=%d capture_frozen=%d capture_count=%lu capture_capacity=%lu capture_overwritten=%lu capture_reason=%s\n",
            ramCapture.enabled, ramCapture.frozen, static_cast<unsigned long>(ramCapture.count),
            static_cast<unsigned long>(CAPTURE_CAPACITY),
            static_cast<unsigned long>(ramCapture.overwritten), captureReason);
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
    message("# Commands (newline): arm | stop | zero | calibrate | status | header | help | log 0/1 | capture 0/1 | capture clear | dump\n"
            "# Settings: kp 50 | ki 0 | kd 12 | target 0 | limit 0..%d | accel 30000 | sign 1/-1 | tau 0.5 | rate_hz 30\n"
            "# limit 0 disables the optional speed cap (default). Pulse-generator ceiling remains. Hold upright/still 0.5 s before arm. Settings are RAM only.\n",
            MAX_STEP_RATE_STEPS_S);
}

void handleCommand(char *line)
{
    char *command = strtok(line, " \t");
    if (!command) return;
    char *argument = strtok(nullptr, " \t");
    char *extra = strtok(nullptr, " \t");
    if (extra)
    {
        message("# ERROR: too many arguments\n");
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
            ramCapture.clear();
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
                pid.targetDeg = attitude.tiltDeg;
                pid.reset();
                uprightSinceUs = 0;
                printStatus();
            }
        }
        else if (strcmp(command, "arm") == 0)
        {
            uint32_t nowUs = micros();
            if (!calibrated)
            {
                message("# Cannot arm: no valid gyro calibration. Support upright/still and send 'calibrate'.\n");
            }
            else if (!imuHealthy || nowUs - lastSampleUs > SENSOR_TIMEOUT_US)
            {
                message("# Cannot arm: IMU data unhealthy or stale (age %lu ms). Check sensor updates. Calibration is retained.\n",
                        static_cast<unsigned long>((nowUs - lastSampleUs) / 1000));
            }
            else if (fabsf(attitude.tiltDeg - pid.targetDeg) > ARM_ANGLE_DEG
                     || !fallProtection.uprightForArming(attitude.gravity, accelerationG, uprightZSign,
                                                         pid.targetDeg, ARM_ANGLE_DEG))
            {
                float targetRad = pid.targetDeg * balance::DEG_TO_RAD_F;
                Vector3 targetGravity{sinf(targetRad), 0, uprightZSign * cosf(targetRad)};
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
                if (ramCapture.enabled)
                {
                    ramCapture.clear();
                    captureReason = "none";
                }
                pid.reset();
                portENTER_CRITICAL(&motorMux);
                timerTimedOut = false;
                portEXIT_CRITICAL(&motorMux);
                commandMotors(0);
                fallProtection.latched = false; // Explicit rearm after upright checks only.
                if (MOTOR_ENABLE_PIN >= 0) digitalWrite(MOTOR_ENABLE_PIN, LOW);
                armed = true;
                portENTER_CRITICAL(&motorMux);
                motorOutputEnabled = true;
                portEXIT_CRITICAL(&motorMux);
                stateReason = "armed";
                message("# ARMED\n");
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
        pid.targetDeg = value;
        uprightSinceUs = 0;
    }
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
        if (armed) { message("# ERROR: send 'stop' before changing capture\n"); return; }
        // Repeated subscription after startup must not erase a frozen attempt.
        ramCapture.enabled = value == 1;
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
    static char line[80];
    static size_t length = 0;
    static bool overflow = false;
    // Bound parsing work so an input flood cannot monopolize control.
    for (int count = 0; count < 32 && Serial.available(); count++)
    {
        char character = Serial.read();
        if (character == '\r' || character == '\n')
        {
            if (overflow) message("# ERROR: command too long\n");
            else if (length > 0) { line[length] = '\0'; handleCommand(line); }
            length = 0;
            overflow = false;
        }
        else if (length < sizeof(line) - 1 && !overflow) line[length++] = character;
        else overflow = true;
    }
}

void updateControl()
{
    uint32_t nowUs = micros();
    if (armed && nowUs - lastSampleUs > SENSOR_TIMEOUT_US) disarm("sensor_timeout");
    if (nowUs - lastPollUs < CONTROL_INTERVAL_US) return;
    uint32_t pollElapsedUs = nowUs - lastPollUs;
    missedPeriods += pollElapsedUs / CONTROL_INTERVAL_US - 1;
    lastPollUs = nowUs;
    Vector3 accel;
    Vector3 gyro;
    float temperatureC;
    uint32_t errorsBefore = i2cErrors;
    if (!readImu(accel, gyro, temperatureC))
    {
        imuHealthy = false;
        uprightSinceUs = 0;
        if (armed && i2cErrors != errorsBefore) disarm("imu_read_error");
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
        if (armed) disarm("control_timing_gap");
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
    bool upright = fallProtection.uprightForArming(attitude.gravity, accelerationG, uprightZSign,
                                                  pid.targetDeg, ARM_ANGLE_DEG)
                   && attitude.gyroDps.norm() <= 10;
    if (!upright) uprightSinceUs = 0;
    else if (uprightSinceUs == 0) uprightSinceUs = nowUs;
    if (armed && fallProtection.update(attitude.gravity, accelerationG, uprightZSign, pid.targetDeg))
    {
        disarm("fallen");
    }
    if (armed)
    {
        float output = pid.update(attitude.tiltDeg, attitude.tiltRateDps, dt);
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
    message("%lu,%s,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.2f,%.1f,%.1f,%d,%.1f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%lu,%lu,%lu,%lu,%.2f,%.2f,%.2f,%.4f,%d\n",
            static_cast<unsigned long>(nowMs), armed ? "armed" : stateReason,
            attitude.tiltDeg, attitude.accelTiltDeg, attitude.tiltRateDps,
            accelerationG.x, accelerationG.y, accelerationG.z,
            measuredGyroDps.x, measuredGyroDps.y, measuredGyroDps.z,
            attitude.accelNormG, attitude.accelTrust, attitude.headingDeg, attitude.magNormUt,
            magHealthy, attitude.temperatureC, pid.targetDeg, pid.errorDeg,
            pid.pTerm, pid.iTerm, pid.dTerm, pid.rawAccelerationStepsS2, pid.appliedAccelerationStepsS2, commandedStepsS,
            pid.saturated, pid.accelerationLimited, static_cast<unsigned long>(sampleDtUs),
            static_cast<unsigned long>(missedPeriods), static_cast<unsigned long>(i2cErrors),
            static_cast<unsigned long>(droppedLogs), pid.kp, pid.ki, pid.kd,
            WHEEL_KINEMATICS.speedFromPulseRate(commandedStepsS), fallProtection.latched);
}

void setup()
{
    pid.maxRateStepsS = MAX_STEP_RATE_STEPS_S;
    fallProtection.fallAngleDeg = FALL_ANGLE_DEG;
    Serial.setTxBufferSize(2048);
    Serial.begin(115200);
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
    calibrateGyro();
    printHelp();
    printStatus();
    message("# Live measurements are off. The PC recorder enables RAM capture and downloads it on quit.\n");
}

void loop()
{
    bool watchdogExpired;
    portENTER_CRITICAL(&motorMux);
    watchdogExpired = timerTimedOut;
    portEXIT_CRITICAL(&motorMux);
    if (armed && watchdogExpired) disarm("step_watchdog");
    updateControl();
    readCommands();
    if (captureDumpActive) sendCaptureDump();
    else logTelemetry();
    delay(1);
}
