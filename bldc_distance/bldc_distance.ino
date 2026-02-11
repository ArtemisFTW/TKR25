#include <Servo.h>

Servo flywheel;
Servo roller;

float x = 0;
float vel = 0;
int rpm_f = 0;
int rpm_r = 0;

void setup() {
  Serial.begin(9600);
  flywheel.attach(8);
  roller.attach(9);
  flywheel.writeMicroseconds(1000);
  roller.writeMicroseconds(1000);
  Serial.println("Enter distance in metres: ");
  delay(3000);
}

void loop() {
  if (Serial.available()) {
    float inputdist = Serial.parseFloat();

    if (inputdist >= 1 && inputdist <= 8) {
      x = inputdist;

      if (x == 1) {
        flywheel.writeMicroseconds(1000);
        roller.writeMicroseconds(1000);
        Serial.println("Speed set to 1000 (idle)");
      } 
      else if (x < 2.1) {
        flywheel.writeMicroseconds(1000);
        roller.writeMicroseconds(1000);
        Serial.println("Distance too short, not safe to shoot.");
      } 
      else {
        vel = velocity(x);
        rpm_f = rpm_fly(vel);
        rpm_r = rpm_roll(vel);

        flywheel.writeMicroseconds(rpm_f);
        roller.writeMicroseconds(rpm_r);

        Serial.print("Flywheel PWM: ");
        Serial.print(rpm_f);
        Serial.print(" || Roller PWM: ");
        Serial.println(rpm_r);
      }
    } else {
      Serial.println("Enter distance between 1 and 8 meters.");
    }
  }
}

float velocity(float x) {
  float g = 9.81;
  float tan_theta = 0.577; // tan(30°)
  float cos_theta = 0.866; // cos(30°)
  float y = 1.2; // basket height above flywheel

  float num = g * x * x;
  float den = 2 * cos_theta * cos_theta * (x * tan_theta - y);
  if (den <= 0) return 0; 
  return sqrt(num / den);
}

int rpm_fly(float vel) {
  int rpm = (vel * 30) / (3.14 * 0.15); // 0.15 m flywheel diameter
  rpm = constrain(rpm, 691, 3163);
  int pwm = map(rpm, 691, 3163, 1100, 2000);
  return pwm;
}

int rpm_roll(float vel) {
  int rpm = (vel * 30) / (3.14 * 0.08); // 0.08 m roller diameter
  rpm = constrain(rpm, 1294, 5910);
  int pwm = map(rpm, 1294, 5910, 1100, 2000);
  return pwm;
}
