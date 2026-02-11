//Call ps_setup() in void setup()
//Call ps_read() in void loop()

#include <RoboClaw.h>
#include <MPU6050_light.h>
#include "Wire.h"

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

MPU6050 mpu(Wire);//imu object

////////roboclaw address and objects////////////
RoboClaw roboclaw(&Serial1, 10000);
RoboClaw roboclaw2(&Serial2, 10000);
/////////////////////////////////////////////////

////////variables for drive PID//////////////////
float kp = 2.1;
float kd = 0.99;
float ki = 0.005;
float error_prev = 0.0;
float endpoint = 0;
float error = 0;
float sum = 0;
float diff = 0;
float output = 0;
/////////////////////////////////////////////////

/////////ps disconnect variables/////////////////
int counter = 0;
int limit = 5;
/////////////////////////////////////////////////

int prevMillis = 0;
int xj1Offset = 0, yj1Offset = 0, xj2Offset = 0, yj2Offset = 0, calibrateFlag = 0, prevComp = 0;

int xj1 = 0, yj1 = 0, xj2 = 0, yj2 = 0, pot1 = 0, pot2 = 0, pot3 = 0, pot4 = 0; //analog values(serially received from remote);
int butt[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}; //digital values(serially received from remote);

uint8_t RX[16] = {100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100};
int RX_range = 200, RX_raw = 255, RX_ad = 255, RX_count = 0;
uint8_t TX[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
int flag[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
uint8_t TX_raw = 200, TX_ad = 201, TX_flag = 0;

bool ps_setup() {
  UBRR3H = BAUDRATE >> 8;
  UBRR3L = BAUDRATE;
  UCSR3B = 0b10011000; //enable RXEN TXEN
  UCSR3C = 0b00000110;
}

ISR(USART3_RX_vect)
{
  RX_count = 1;
  RX_raw = UDR3;
  if ((RX_raw > 200) && (RX_raw < 255))
  {
    RX_ad = RX_raw;
    if ((RX_raw > 230) && (RX_raw < 247))
    {
      uint8_t r_temp0 = (RX_raw - 231);
      butt[r_temp0] = 1;
    }
  }
  else if ((RX_raw >= 0) && (RX_raw < 201))
  {
    uint8_t r_temp1 = (RX_ad - 201);
    if (r_temp1 < 16)
    {
      RX[r_temp1] = RX_raw;
    }
  }
}

/////////////READ DATA FROM CONTROLLER///////////////////
bool ps_read() {
  RX_count = 0;
  xj1 = map(RX[0], 0, RX_range, (-pwm_range), pwm_range);
  yj1 = map(RX[1], 0, RX_range, pwm_range, (-pwm_range));
  xj2 = map(RX[2], 0, RX_range, (-pwm_range), pwm_range);
  yj2 = map(RX[3], 0, RX_range, pwm_range, (-pwm_range));
  pot1 = map(RX[4], 0, RX_range, 0, 255);
  pot2 = map(RX[5], 0, RX_range, 0, 255);

  if (butt[PS_START] == 1)
  {
    Serial.println("Start");
    butt[PS_START] = 0;
  }
  if (butt[PS_SELECT] == 1)
  {
    Serial.println("Select");
    butt[PS_SELECT] = 0;
  }
  if (butt[PS_UP] == 1)
  {
    Serial.println("Up");
    endpoint+=90;
    butt[PS_UP] = 0;
  }
  if (butt[PS_DOWN] == 1)
  {
    Serial.println("Down");
    endpoint-=90;
    butt[PS_DOWN] = 0;
  }
  if (butt[PS_LEFT] == 1)
  {
    Serial.println("left");
    endpoint-=30;
    butt[PS_LEFT] = 0;
  }
  if (butt[PS_RIGHT] == 1)
  {
    Serial.println("right");
    endpoint+=30;
    butt[PS_RIGHT] = 0;
  }
  if (butt[PS_SQUARE] == 1)
  {
    Serial.println("square");
    butt[PS_SQUARE] = 0;
  }
  if (butt[PS_CIRCLE] == 1)
  {
    Serial.println("circle");
    butt[PS_CIRCLE] = 0;
  }
  if (butt[PS_TRIANGLE] == 1)
  {
    Serial.println("triangle");
    butt[PS_TRIANGLE] = 0;
  }
  if (butt[PS_CROSS] == 1)
  {
    Serial.println("cross");
    butt[PS_CROSS] = 0;
  }
  if (butt[PS_L1] == 1)
  {
    Serial.println("L1");
    butt[PS_L1] = 0;
  }
  if (butt[PS_R1] == 1)
  {
    Serial.println("R1");
    butt[PS_R1] = 0;
  }
  if (butt[PS_L2] == 1)
  {
    butt[PS_L2] = 0;
  }
  if (butt[PS_R2] == 1)
  {
    butt[PS_R2] = 0;
  }
  if (butt[PS_L3] == 1)
  {
    Serial.println("L3");
    butt[PS_L3] = 0;
  }
  if (butt[PS_R3] == 1)
  {
    Serial.println("R3");
    butt[PS_R3] = 0;
  }
}

////////////////////////PID////////////////////////////////
float pid_drive() {
  float proportional, derivative, intergral;
  error = endpoint - mpu.getAngleZ();
  proportional = (kp * error);
  diff = error - error_prev;
  sum = sum + error;
  derivative = kd * diff;
  intergral = ki * sum;
  output = proportional + derivative + intergral;
  error_prev = error;
  return output;
}
///////////////////////////////////////////////////////////////////

///////////////////////inverse/////////////////////////
void inverse_kinematics(float X, float Y, float Z ) {
  X = map(X, -255, 255, -45000, 45000);
  Y = map(Y, -255, 255, -45000, 45000);
  Z = map(Z, -255, 255, -45000, 45000);
  float v1 = (0.333 * X) + (0.577 * Y) + (0.333 * Z);
  float v2 = (-0.666 * X) + (0 * Y) + (0.333 * Z);
  float v3 = (0.333 * X) + (-0.577 * Y) + (0.333 * Z);
   
  roboclaw.DutyM1(128, v1);
  roboclaw.DutyM2(128, -v2);
  roboclaw2.DutyM2(129, v3);

  Serial.print(" | | error = "); Serial.print(error);
  Serial.print(" | | sum = "); Serial.print(sum);
  Serial.print(" | | angle = "); Serial.print(mpu.getAngleZ());
  //Serial.print(" | | xj1 = "); Serial.print(xj1);
  //Serial.print(" | | yj1 = "); Serial.println(yj1);
  Serial.print(" | | endpoint = "); Serial.println(endpoint);

}
///////////////////////////////////////////////////////////

////////////////field oriented drive////////////////////////
void fod() {
  float pi = 3.1415926;
  float angle1 = (mpu.getAngleZ()) * (pi / 180);
  float x = (xj1*cos(angle1))-(yj1*sin(angle1)); 
  float y = (xj1*sin(angle1))+(yj1*cos(angle1));
  yj1 = y;
  xj1 = x;
}
/////////////////////////////////////////////////////////////

//////////////////////////ps_disconnect///////////////////////////
void ps_disconnect() {
  if (RX_count == 0) {
    counter++;
  }
  if (RX_count == 1) {
    counter = 0;
  }
  if (counter >= limit) {
    xj1 = 0;
    yj1 = 0;
    inverse_kinematics(0, 0, 0);
    //Serial.println("PS disconnected");
  }
}
///////////////////////////////////////////////////////////////////

////////////////////////check_motor///////////////////////////////
void check_motor() {
  roboclaw.DutyM1(128, 5000);
  roboclaw.DutyM2(128, -5000);
  roboclaw2.DutyM2(129, 5000);
}
/////////////////////////////////////////////////////////////////

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
  ps_setup();
  Serial.println("code in setup");
  Wire.begin();
  mpu.setAddress(0x68);
  byte status = mpu.begin();
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  while (status != 0) {
    Serial.println("gyro failing");
  }
  delay(1000);
  mpu.calcOffsets();
  roboclaw.begin(115200);
  roboclaw2.begin(115200);
}

void loop() {
  ps_disconnect();
  if (counter < limit) {
    ps_read();
    fod();
    inverse_kinematics(xj1, yj1, pid_drive());
  }
  //check_motor();
}
