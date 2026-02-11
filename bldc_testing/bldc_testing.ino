#include <Servo.h>

// BLDCs
Servo esc1;  // ESC 1 → pin 8
int speed1 = 1000;  // Default speed for BLDC
int speed2 = 1000;

void setup() {
  Serial.begin(9600);

  // Attach ESCs
  esc1.attach(8);


  esc1.writeMicroseconds(1000);

  Serial.println("Enter speed (1000-2000), or 1 to stop all motors.");
  delay(3000); // ESC arming time

}

void loop() {
  if (Serial.available()) {
    int inputSpeed1 = Serial.parseInt();

    if (inputSpeed1 >= 1 && inputSpeed1 <= 2000) {
      speed1 = inputSpeed1;

      if (speed1 == 1) {
        // Stop BLDC motors
        esc1.writeMicroseconds(1000);
        Serial.println("All motors stopped.");
      }
      else {
        // Run BLDCs at specified speed
        esc1.writeMicroseconds(speed1);
        Serial.print("BLDC Speed1: "); Serial.println(speed1);
      }
    }
  }

  delay(10);  // Helps with serial stability
}
