#include <Arduino.h>

const int STEP_1 = 4;   // D4
const int DIR_1  = 16;  // RX2
const int STEP_2 = 5;   // D5
const int DIR_2  = 18;  // D18

const int STEPS_PER_MOVE = 800;
const int PULSE_US = 500;  // 500 HIGH + 500 LOW = 1000 steps/sec

void setup() {
  Serial.begin(115200);

  pinMode(STEP_1, OUTPUT);
  pinMode(DIR_1, OUTPUT);
  pinMode(STEP_2, OUTPUT);
  pinMode(DIR_2, OUTPUT);

  digitalWrite(STEP_1, LOW);
  digitalWrite(STEP_2, LOW);
  digitalWrite(DIR_1, LOW);
  digitalWrite(DIR_2, LOW);

  delay(1000);
  Serial.println("Two-motor test starting");
}

void loop() {
  static bool direction = false;

  digitalWrite(DIR_1, direction);
  digitalWrite(DIR_2, direction);
  delay(10);

  Serial.printf("Both motors: %d steps, DIR %s\n",
                STEPS_PER_MOVE, direction ? "HIGH" : "LOW");

  for (int i = 0; i < STEPS_PER_MOVE; i++) {
    digitalWrite(STEP_1, HIGH);
    digitalWrite(STEP_2, HIGH);
    delayMicroseconds(PULSE_US);

    digitalWrite(STEP_1, LOW);
    digitalWrite(STEP_2, LOW);
    delayMicroseconds(PULSE_US);
  }

  Serial.println("Pausing, then reversing");
  delay(1000);
  direction = !direction;
}