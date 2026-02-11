#include <RoboClaw.h>
#include<Servo.h>
#include <Wire.h>
#include <MPU6050_light.h>

//////mode and speed//////
int mode1 = 0;
int mode2 = 0;
int mode3 = 0;
int mode4 = 0;
float v1 = 0, v2 = 0, v3 = 0;
float maxspeed = 32000;
/////////////////////////////

////////bldc and feeder//////////
Servo flywheel;
Servo roller;
int bldc_stat = 0;
int feed = 0;

float speed1 = 10, speed2 = 10; //////////for now 15 orig 10
float mult = 0.5;

int bldc1, bldc2 = 0;
int reset = 0;

int amp1 = 6;   ///amp1 is black mounted
int le_amp1 = 34;
int re_amp1 = 36;

int amp2 = 3;   //amp2 is ylw mounted
int le_amp2 = 38;
int re_amp2 = 40;

int feed_up = 0;
int feed_down = 0;
////////////PID///////////////
float target = 0;
float output = 0;
float integral = 0;
float proportional = 0;
float derivative = 0;
float lastError = 0;
float piderror = 0;
float kp = 6;
float ki = 0.006;
float kd = 10;
float printp = 0, printi = 0, printd = 0;

float xx = 0, yy = 0;
/////////ps dis//////////
int count_RX = 0;

////////////define all/////////
#define BAUD 9600
#define BAUDRATE  ((F_CPU/(BAUD*16UL)-1))
#define pwm_range 115
#define PS_L1 0
#define PS_R1 1
#define PS_L2 2
#define PS_R2 3
#define PS_L3 4
#define PS_R3 5
#define PS_TRIANGLE 6
#define PS_SQUARE 7
#define PS_CROSS 8
#define PS_CIRCLE 9
#define PS_UP 10
#define PS_LEFT 11
#define PS_DOWN 12
#define PS_RIGHT 13
#define PS_START 14
#define PS_SELECT 15

/////////////////////

MPU6050 mpu(Wire);
RoboClaw roboclaw(&Serial2, 10000);

int prevMillis = 0;
int xj1Offset = 0, yj1Offset = 0, xj2Offset = 0, yj2Offset = 0, calibrateFlag = 0, prevComp = 0;

int xj1 = 0, yj1 = 0, xj2 = 0, yj2 = 0, pot1 = 0, pot2 = 0, pot3 = 0, pot4 = 0; //analog values(serially received from remote)
int butt[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};  //digital values(serially received from remote)

uint8_t RX[16] = {100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100};
int RX_range = 200, RX_raw = 255, RX_ad = 255, RX_count = 0;
uint8_t TX[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
int flag[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
uint8_t TX_raw = 200, TX_ad = 201, TX_flag = 0;

bool ps_setup() {
  UBRR3H = BAUDRATE >> 8;
  UBRR3L = BAUDRATE;
  UCSR3B = 0b10011000;
  UCSR3C = 0b00000110;
}

ISR(USART3_RX_vect) {
  RX_count = 1;
  RX_raw = UDR3;
  if ((RX_raw > 200) && (RX_raw < 255)) {
    RX_ad = RX_raw;
    if ((RX_raw > 230) && (RX_raw < 247))
    {
      uint8_t r_temp0 = (RX_raw - 231);
      butt[r_temp0] = 1;
    }
  }
  else if ((RX_raw >= 0) && (RX_raw < 201)) {
    uint8_t r_temp1 = (RX_ad - 201);
    if (r_temp1 < 16)
    {
      RX[r_temp1] = RX_raw;
    }
  }
}
//////////////ps read///////////
bool ps_read() {
  RX_count = 0;
  xj1 = map(RX[0], 0, RX_range, (-pwm_range), pwm_range);
  yj1 = map(RX[1], 0, RX_range, pwm_range, (-pwm_range));
  xj2 = map(RX[2], 0, RX_range, (-pwm_range), pwm_range);
  yj2 = map(RX[3], 0, RX_range, pwm_range, (-pwm_range));
  pot1 = map(RX[4], 0, RX_range, 0, 255);
  pot2 = map(RX[5], 0, RX_range, 0, 255);

  if (xj1 < 30 && xj1 > -30) xj1 = 0;
  if (xj2 < 30 && xj2 > -30) xj2 = 0;
  if (yj1 < 30 && yj1 > -30) yj1 = 0;
  if (yj2 < 30 && yj2 > -30) yj2 = 0;

  if (butt[PS_START] == 1) {
    //Serial.println("Start");
    speed1 = 10;
    speed2 = 10;
    butt[PS_START] = 0;
  }

  if (butt[PS_SELECT] == 1) {
    //Serial.println("Select");
    asm volatile ("jmp 0");
    butt[PS_SELECT] = 0;
  }

  if (butt[PS_UP] == 1) {
    if (mode1 == 1) {
      target += 5; //clockwise 90 degree
      kp = 5.7;
      ki = 0.001;
      kd = 9.7;
    }
    if (mode2 == 1) {
      target += 90;
    }
    kp = 5.2;
    ki = 0.0005;
    kd = 9.5;
    butt[PS_UP] = 0;
  }

  if (butt[PS_DOWN] == 1) {
    if (mode1 == 1) target -= 5; //anticlockwise 90 degree
    if (mode2 == 1) {
      target -= 90;
    }
    kp = 5.2;
    ki = 0.0005;
    kd = 9.7;
    butt[PS_DOWN] = 0;
  }

  if (butt[PS_LEFT] == 1) {
    target += 30; //clockwise 30 degree
    kp = 5.2;
    ki = 0.0005;
    kd = 9.5;
    butt[PS_LEFT] = 0;
  }

  if (butt[PS_RIGHT] == 1) {
    target -= 30; //anticlockwise 30 degree
    kp = 5.2;
    ki = 0.0005;
    kd = 9.3;
    butt[PS_RIGHT] = 0;
  }

  if (butt[PS_SQUARE] == 1) {
    //Serial.println("square");
    speed1 -= mult;
    if (speed1 < 10) {
      speed1 = 10;
    }
    butt[PS_SQUARE] = 0;
  }

  while (butt[PS_CIRCLE] == 1) {
    //Serial.println("circle");
    speed2 += mult;
    if (speed2 > 20) {
      speed2 = 10;
    }
    butt[PS_CIRCLE] = 0;
  }

  if (butt[PS_TRIANGLE] == 1) {
    speed1 += mult;
    if (speed1 > 20) {
      speed1 = 10;
    }
    butt[PS_TRIANGLE] = 0;
  }

  if (butt[PS_CROSS] == 1) {
    speed2 -= mult;
    if (speed2 < 10) {
      speed2 = 10;
    }
    butt[PS_CROSS] = 0;
  }

  if (butt[PS_L1] == 1) {
    Serial.println("L1");
    if (feed == 0) {
      feed = 1;
    }
    else {
      feed = 0;
    }
    butt[PS_L1] = 0;
  }

  if (butt[PS_R1] == 1) {
    //Serial.println("R1");
    if (bldc_stat == 0) {
      bldc_stat = 1;
    }
    else {
      bldc_stat = 0;
    }
    butt[PS_R1] = 0;
  }

  if (butt[PS_L2] == 1) {
    butt[PS_L2] = 0;
  }

  if (butt[PS_R2] == 1) {
    butt[PS_R2] = 0;
  }

  if (butt[PS_L3] == 1) {
    Serial.println("L3");
    butt[PS_L3] = 0;
  }

  if (butt[PS_R3] == 1) {
    //Serial.println("R3");
    butt[PS_R3] = 0;
  }
}
//////////////////////

//////////setup/////////////
void setup() {
  ps_setup();
  roboclaw.begin(115200);
  Serial.begin(9600);
  Wire.begin();

  byte status = mpu.begin();
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  while (status != 0) { } // stop everything if could not connect to MPU6050

  Serial.println(F("Calculating offsets, do not move MPU6050"));
  mpu.calcOffsets(); // gyro and accelero
  Serial.println("Done!\n");
  flywheel.attach(8);
  roller.attach(9);
  flywheel.writeMicroseconds(1000);
  roller.writeMicroseconds(1000);

  pinMode(amp1, OUTPUT);
  pinMode(re_amp1, OUTPUT);
  pinMode(le_amp1, OUTPUT);

  pinMode(amp2, OUTPUT);
  pinMode(re_amp2, OUTPUT);
  pinMode(le_amp2, OUTPUT);


}
//////////////////////

////////loop//////
void loop() {
  //Serial.println("hello");
  dis_ps();
  if (count_RX <= 105)
  {
    ps_read();
    modecheck();
    if(mode1==1 || mode2==1){
    fod();
    inv_kin(xj1, yj1, PID());
    }
    feeder();
    bldc();
  }
}
///////////////

////angle() function///////
float angle() {
  mpu.update();
  float angle_z = mpu.getAngleZ();
  //  timer = millis();
  //Serial.println(angle_z);
  return angle_z;
}
////////////////////////

//PS_disconnect code block//////
void dis_ps() {
  if (RX_count == 0) {
    count_RX++;
  }
  if (RX_count == 1) {
    count_RX = 0;
  }
  if (count_RX >= 35) {
    xj1 = 0;
    yj1 = 0;
    roboclaw.DutyM1(128, 0);
    roboclaw.DutyM2(128, 0);// if on other roboclaw M1 129 -v2
    roboclaw.DutyM2(129, 0);
    flywheel.writeMicroseconds(1000);
    roller.writeMicroseconds(1000);
    digitalWrite(re_amp2, LOW);
    digitalWrite(le_amp2, LOW);
    digitalWrite(re_amp1, LOW);
    digitalWrite(le_amp1, LOW);
    analogWrite(amp2, 0);
    analogWrite(amp1, 0);
    Serial.println("PS disconnected");
  }
}
///////////////////////

///////////mode///////////////
void modecheck() {
  if (xj2 > 100) {
    mode1 = 1;
    mode2 = 0;
    mode3 = 0;
    mode4 = 0;
  }
  if (xj2 < -100) {
    mode1 = 0;
    mode2 = 1;
    mode3 = 0;
    mode4 = 0;
  }
  if (yj2 > 100) {
    mode1 = 0;
    mode2 = 0;
    mode3 = 1;
    mode4 = 0;
  }
  if (yj2 < -100) {
    mode1 = 0;
    mode2 = 0;
    mode3 = 0;
    mode4 = 1;
  }
  //Serial.print("xj2 ");Serial.print(xj2);
  //Serial.print(" || yj2");Serial.print(yj2);
  //  Serial.print(" ||mode1 ");Serial.print(mode1);
  //    Serial.print(" ||mode2 ");Serial.print(mode2);
  //  Serial.print(" || mode3 ");Serial.print(mode3);
  //  Serial.print(" || mode4 ");Serial.println(mode4);

}
//////////////////////

////fod code block/////
void fod() {
  float pi = 3.1415926;
  float theta = (angle() * (pi / 180));

  float xx = ((xj1 * cos(theta)) + (yj1 * sin(theta)));
  float yy = ((-xj1 * sin(theta)) + (yj1 * cos(theta)));
    Serial.print("xj1: ");Serial.print(xj1);
    Serial.print(" || yj1: ");Serial.print(yj1);
    Serial.print("xx: ");Serial.print(xx);
    Serial.print(" || yy: ");Serial.print(yy);
  xj1=xx;
  yj1=yy;
}
////////////////////

//Inverse Kinematis code block///////
void inv_kin(float X, float Y, float Z) {

  float z = map(Z, -255, 255, -45000, 45000); //maps value of output with range of speed of motors
  float x = map(X, -255, 255, -95000, 95000); //maps xj1 values to max speed of motors
  float y = map(Y, -255, 255, -95000, 95000); //maps yj1 values to max speed of motors

  x = -x;
  y = -y;
  z = -z;
  //inverse kinematics equation for each motor
  v1 = (0.3333 * z) - (0.66667 * x);
  v2 = (0.3333 * x) - (0.57735 * y) + (0.3333 * z);
  v3 = (0.3333 * x) + (0.57735 * y) + (0.3333 * z);

  //constrain speed to max values
  v1 = constrain(v1, -maxspeed, maxspeed);
  v2 = constrain(v2, -maxspeed, maxspeed);
  v3 = constrain(v3, -maxspeed, maxspeed);

  roboclaw.DutyM1(128, -v3);
  roboclaw.DutyM2(128, -v2);// if on other roboclaw M1 129 -v2
  roboclaw.DutyM2(129,  v1);

//  Serial.print("v1 = "); Serial.print(v1);
//  Serial.print(" || v2 = "); Serial.print(v2);
//  Serial.print(" || v3 = "); Serial.print(v3);
  //Serial.print("end = "); Serial.print(output);
  Serial.print(" || target = "); Serial.print(target);
  Serial.print(" || current = "); Serial.println(angle());
//  Serial.print(" || error = "); Serial.print(piderror);
//  Serial.print("proportional"); Serial.print(printp);
//  Serial.print(" || integral"); Serial.print(printi);
//  Serial.print(" || derivative"); Serial.println(printd);
}
///////////////////////////////

//PID application code block/////////
float PID() {
  piderror = target - angle();

  integral += piderror;
  proportional = piderror;
  derivative = piderror - lastError;

  printp = proportional * kp;
  printi = integral * ki;
  printd = derivative * kd;

  output = printp + printi + printd; //PID equation

  output = constrain(output, -255, 255);

  lastError = piderror;
  return output;
}
//////////////////////

///////feeder//////////
void feeder() {
  if (feed == 1) {
      analogWrite(amp1, 170);  // speed for DC Motor 1
      digitalWrite(le_amp1, HIGH);
      digitalWrite(re_amp1, LOW);

      analogWrite(amp2, 170);  // speed for DC Motor 2
      digitalWrite(le_amp2, HIGH);
      digitalWrite(re_amp2, LOW);
    //Serial.println("Feeder started");
  }
  else {
    digitalWrite(re_amp2, LOW);
    digitalWrite(le_amp2, LOW);
    digitalWrite(re_amp1, LOW);
    digitalWrite(le_amp1, LOW);
    analogWrite(amp2, 0);
    analogWrite(amp1, 0);
    //Serial.println("Feeder stopped");
  }
}
///////////

///////////bldc///////////
void bldc() {
  if (bldc_stat == 0) {
    flywheel.writeMicroseconds(1000);
    roller.writeMicroseconds(1000);
    //Serial.println("Shooting stopped");
  }
  else {
    bldc1 = speed1 * 100;
    bldc2 = speed2 * 100;
    flywheel.writeMicroseconds(bldc1);
    roller.writeMicroseconds(bldc2);
    //Serial.print("Flywheel: "); Serial.print(bldc1); Serial.print("|| Roller: "); Serial.println(bldc2);
  }
}
//////////////////
