#include <Arduino.h>
#include <Wire.h>
#include <MPU9250.h>

// =====================================================
// PINS
// =====================================================

#define STEP_PIN 23
#define DIR_PIN  5

#define SDA_PIN 21
#define SCL_PIN 22

// =====================================================
// MPU9250
// =====================================================

MPU9250 mpu;

// =====================================================
// STEPPER
// =====================================================

const float STEPS_PER_REV = 200.0;
const int STEP_DELAY_US = 500;

// =====================================================
// GYRO FILTER
// =====================================================

const float FILTER_ALPHA = 0.15;
float gyroZFiltered = 0.0;

// =====================================================
// GYRO CALIBRATION
// =====================================================

float gyroZBias = 0.0;

// =====================================================
// ANGLES
// =====================================================

float boardAngle = 0.0;
long targetSteps = 0;
long currentSteps = 0;

// =====================================================
// TIMING  (moved up so setup() can see it)
// =====================================================

unsigned long lastTime = 0;

// =====================================================
// STEP FUNCTION
// =====================================================

void stepMotor(bool direction)
{
    digitalWrite(DIR_PIN, direction ? HIGH : LOW);

    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);

    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);

    if (direction)
        currentSteps++;
    else
        currentSteps--;
}

// =====================================================
// CALIBRATE GYRO
// =====================================================

void calibrateGyro()
{
    Serial.println();
    Serial.println("Calibrating gyro...");
    Serial.println("Keep the board completely still.");

    const int samples = 500;
    float sum = 0.0;

    for (int i = 0; i < samples; i++)
    {
        mpu.update();
        sum += mpu.getGyroZ();
        delay(5);
    }

    gyroZBias = sum / samples;

    Serial.print("Gyro Z bias = ");
    Serial.print(gyroZBias, 4);
    Serial.println(" deg/s");

    Serial.println("Calibration complete.");
    Serial.println();
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
    Serial.begin(115200);
    delay(1000);

    // Stepper
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    digitalWrite(STEP_PIN, LOW);
    digitalWrite(DIR_PIN, LOW);

    // I2C
    Wire.begin(SDA_PIN, SCL_PIN);

    // MPU9250
    Serial.println("Starting MPU9250...");

    if (!mpu.setup(0x68))
    {
        Serial.println("MPU9250 connection failed!");
        while (true)
        {
            delay(1000);
        }
    }

    Serial.println("MPU9250 connected.");

    calibrateGyro();

    lastTime = micros();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{
    if (!mpu.update())
        return;

    unsigned long now = micros();
    float dt = (now - lastTime) / 1000000.0;
    lastTime = now;

    if (dt <= 0 || dt > 0.1)
        return;

    float rawGyroZ = mpu.getGyroZ();
    float gyroZ = rawGyroZ - gyroZBias;

    gyroZFiltered =
        FILTER_ALPHA * gyroZ +
        (1.0 - FILTER_ALPHA) * gyroZFiltered;

    boardAngle += gyroZFiltered * dt;

    targetSteps = (long)(boardAngle * STEPS_PER_REV / 360.0);

    long error = targetSteps - currentSteps;

    if (error > 0)
    {
        stepMotor(true);
    }
    else if (error < 0)
    {
        stepMotor(false);
    }

    static unsigned long lastPrint = 0;

    if (millis() - lastPrint >= 100)
    {
        lastPrint = millis();

        Serial.print("GyroZ: ");
        Serial.print(gyroZFiltered, 2);

        Serial.print(" deg/s | Board angle: ");
        Serial.print(boardAngle, 2);

        Serial.print(" deg | Target steps: ");
        Serial.print(targetSteps);

        Serial.print(" | Motor steps: ");
        Serial.println(currentSteps);
    }
}