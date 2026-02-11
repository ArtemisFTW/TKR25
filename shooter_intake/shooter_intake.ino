#include <Servo.h>

// DC Motor 1 (Black-mounted)
int amp1 = 5;           // PWM
int le_amp1 = 7;       // DIR
int re_amp1 = 6;       // DIR

// DC Motor 2 (Yellow-mounted)
int amp2 = 11;           // PWM
int le_amp2 = 13;       // DIR
int re_amp2 = 12;       // DIR


int speedValue = 1000;  // Default speed for BLDC
int speedValue1=1000;

void setup() {
  Serial.begin(9600);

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
    int inputSpeed1 = Serial.parseInt();

    if ((inputSpeed >= 1 && inputSpeed <= 255)&& (inputSpeed1 >=1 && inputSpeed1 <=255)) {
      speedValue = inputSpeed;
      speedValue1= inputSpeed1;

      if (speedValue == 1 || speedValue1==1) {
        analogWrite(amp1, 0);
        analogWrite(amp2, 0);
        digitalWrite(le_amp1, LOW);
        digitalWrite(re_amp1, LOW);
        digitalWrite(le_amp2, LOW);
        digitalWrite(re_amp2, LOW);

        Serial.println("All motors stopped.");
      } else {
        // Run DC motors forward at constant speed
        analogWrite(amp1, inputSpeed);  // speed for DC Motor 1
        digitalWrite(le_amp1, HIGH);
        digitalWrite(re_amp1, LOW);

        analogWrite(amp2, inputSpeed1);  // speed for DC Motor 2
        digitalWrite(le_amp2, HIGH);
        digitalWrite(re_amp2, LOW);

        Serial.print(speedValue);Serial.print(" || ");Serial.println(speedValue1);
      }
    } else {
      Serial.println("Invalid input. Enter a value between 1 and 2000.");
    }
  }

  delay(10);  // Helps with serial stability
}
