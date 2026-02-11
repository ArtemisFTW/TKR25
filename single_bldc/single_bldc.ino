#include <Servo.h>

// BLDCs
Servo esc1;  // ESC 1 → pin 8
Servo esc2;  // ESC 2 → pin 9 

int speed1 = 1000;  // Default speed for BLDC
int speed2 = 1000;

void setup() {
  Serial.begin(9600);

  // Attach ESCs
  esc1.attach(8);
  esc2.attach(9);
  esc1.writeMicroseconds(1000);
  esc2.writeMicroseconds(1000);

  Serial.println("Enter speed (1000-2000), or 1 to stop all motors.");
  delay(3000); // ESC arming time

}

void loop() {
  if (Serial.available()) {
    int inputSpeed = Serial.parseInt();

    if ((inputSpeed >= 1 && inputSpeed <= 2000)) {

      speed1 = inputSpeed;

      if (speed1 == 1) {
        // Stop BLDC motors
        esc1.writeMicroseconds(1000);
        esc2.writeMicroseconds(1000);
        Serial.println("All motors stopped.");
      }
      else {
        // Run BLDCs at specified speed
        esc1.writeMicroseconds(speed1);
        esc2.writeMicroseconds(speed1);

        Serial.print("BLDC Speed1: "); Serial.print(speed1);
      }
    }
    else {
      Serial.println("Invalid input. Enter a value between 1 and 2000.");
    }
  }

  delay(10);  // Helps with serial stability
}
