#include<Servo.h>


Servo flywheel;
Servo roller;
Servo lock;

int amp1 = 6;   ///amp1 is black mounted
int le_amp1 = 34;
int re_amp1 = 36;

int amp2 = 7;   //amp2 is ylw mounted
int le_amp2 = 45;
int re_amp2 = 46;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
  delay(1000);
  flywheel.attach(8);
  roller.attach(9);
  lock.attach(10);
  flywheel.writeMicroseconds(1000);
  roller.writeMicroseconds(1000);
  //lock.write(0);
  delay(1000);
  pinMode(amp1,OUTPUT);
  pinMode(re_amp1,OUTPUT);
  pinMode(le_amp1,OUTPUT);

  pinMode(amp2,OUTPUT);
  pinMode(re_amp2,OUTPUT);
  pinMode(le_amp2,OUTPUT);

  int pos=0;
  for (pos = 0; pos <= 40; pos -= 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    lock.write(pos);              // tell servo to go to position in variable 'pos'
    delay(15);                       // waits 15 ms for the servo to reach the position
  }
}

void loop() {
  // put your main code here, to run repeatedly:
    //static bool armed=false;
  
    digitalWrite(re_amp2,LOW);
    digitalWrite(le_amp2,HIGH);
    digitalWrite(re_amp1,LOW);
    digitalWrite(le_amp1,HIGH);
    analogWrite(amp2,175);
    analogWrite(amp1,175);

    if(!armed){
    // Keep sending idle throttle to avoid ESC timeout
    roller.writeMicroseconds(1000);
    flywheel.writeMicroseconds(1000);
    }
    if (Serial.available()) {
    int inputSpeed = Serial.parseInt();

    if (inputSpeed >= 1 && inputSpeed <= 2000) {
      if (inputSpeed == 1) {
        roller.writeMicroseconds(1000);
        flywheel.writeMicroseconds(1000);
      } else {
        roller.writeMicroseconds(inputSpeed);
        flywheel.writeMicroseconds(inputSpeed);
      }
      armed = true;
    } else {
      Serial.println("Invalid input. Enter 1–2000.");
    }

    // Clear buffer
    //while (Serial.available()) Serial.read();
  }
}
