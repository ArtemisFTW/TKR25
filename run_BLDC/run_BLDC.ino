#include <Servo.h>

// DC Motor 1 (Black-mounted)
int amp1 = 6;           // PWM
int le_amp1 = 34;       // DIR
int re_amp1 = 36;       // DIR

// DC Motor 2 (Yellow-mounted)
int amp2 = 7;           // PWM
int le_amp2 = 45;       // DIR
int re_amp2 = 46;       // DIR

// BLDCs
Servo esc1;  // ESC 1 → pin 8
Servo esc2;  // ESC 2 → pin 9

int speedValue = 1000;  // Default speed for BLDC

void setup() {
  Serial.begin(9600);

  // Attach ESCs
  esc1.attach(8);
  esc2.attach(9);
  esc1.writeMicroseconds(1000);
  esc2.writeMicroseconds(1000);

  Serial.println("Enter speed (1000-2000), or 1 to stop all motors.");
  delay(3000); // ESC arming time

  // Setup DC motor pins
  pinMode(amp1, OUTPUT);
  pinMode(re_amp1, OUTPUT);
  pinMode(le_amp1, OUTPUT);

  pinMode(amp2, OUTPUT);
  pinMode(re_amp2, OUTPUT);
  pinMode(le_amp2, OUTPUT);
}

void loop() {
  if (Serial.available()) {
    int inputSpeed = Serial.parseInt();

    if (inputSpeed >= 1 && inputSpeed <= 2000) {
      speedValue = inputSpeed;

      if (speedValue == 1) {
        // Stop BLDC motors
        esc1.writeMicroseconds(1000);
        esc2.writeMicroseconds(1000);

        // Stop DC motors
        analogWrite(amp1, 0);
        analogWrite(amp2, 0);
        digitalWrite(le_amp1, LOW);
        digitalWrite(re_amp1, LOW);
        digitalWrite(le_amp2, LOW);
        digitalWrite(re_amp2, LOW);

        Serial.println("All motors stopped.");
      } else {
        // Run BLDCs at specified speed
        esc1.writeMicroseconds(speedValue);
        esc2.writeMicroseconds(speedValue);

        Serial.print("BLDC Speed set to: ");
        Serial.println(speedValue);

        // Run DC motors forward at constant speed
        analogWrite(amp1, 170);  // speed for DC Motor 1
        digitalWrite(le_amp1, HIGH);
        digitalWrite(re_amp1, LOW);

        analogWrite(amp2, 170);  // speed for DC Motor 2
        digitalWrite(le_amp2, HIGH);
        digitalWrite(re_amp2, LOW);
      }
    } else {
      Serial.println("Invalid input. Enter a value between 1 and 2000.");
    }
  }

  delay(10);  // Helps with serial stability
}
