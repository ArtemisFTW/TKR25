#include "MPU6050_light.h"
#include "Wire.h"
int gz;  //gyro z angle

MPU6050 mpu(Wire);
int kp,ki,kd; //pid values
float error,lasterror=0;
float endpoint=30;    //to move it 30*
void setup() {
  // put your setup code here, to run once:
Serial.begin(9600);
mpu.begin();
mpu.setAddress(0x86);     //remember to add address connect a4 a5 foc scl and sda
}

void loop() {
  // put your main code here, to run repeatedly:
  mpu.update();
  gz=mpu.getAngleZ();
  Serial.print(gz);
}

