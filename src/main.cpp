#include <Arduino.h>

#define STEP_PIN 23
#define DIR_PIN  22

// Change this to match your motor/DRV8825 microstepping setup
const int STEPS_PER_REV = 200;

// Delay between STEP pulses in microseconds
const int STEP_DELAY_US = 1000;

void setup()
{
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);

    digitalWrite(STEP_PIN, LOW);
    digitalWrite(DIR_PIN, LOW);

    Serial.begin(115200);
    Serial.println("DRV8825 stepper test");
}

void moveStepper(int steps, bool direction)
{
    digitalWrite(DIR_PIN, direction ? HIGH : LOW);

    for (int i = 0; i < steps; i++)
    {
        digitalWrite(STEP_PIN, HIGH);
        delayMicroseconds(STEP_DELAY_US);

        digitalWrite(STEP_PIN, LOW);
        delayMicroseconds(STEP_DELAY_US);
    }
}

void loop()
{
    Serial.println("Clockwise");
    moveStepper(STEPS_PER_REV, true);

    delay(1000);

    Serial.println("Counter-clockwise");
    moveStepper(STEPS_PER_REV, false);

    delay(1000);
}


