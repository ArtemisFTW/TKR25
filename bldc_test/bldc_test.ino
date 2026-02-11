#include <Servo.h>

Servo esc;

int escPin = 8;

void setup() {
  esc.attach(escPin,1000,2000);
  delay(1000);
}

void loop() {
  esc.write(2000);
  delay(1000);

}
