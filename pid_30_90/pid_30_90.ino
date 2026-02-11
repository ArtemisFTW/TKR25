//Call ps_setup() in void setup()
//Call ps_read() in void loop()
#include <RoboClaw.h>
#include <Wire.h>
#include <MPU6050_light.h>

#define BAUD 9600
#define BAUDRATE ((F_CPU / (BAUD * 16UL) - 1))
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

MPU6050 mpu(Wire);
RoboClaw roboclaw(&Serial2, 10000);
RoboClaw roboclaw2(&Serial1, 10000);
double prev = 0;
double error = 0;
double setpoint = 0;
double kp, ki, kd;
double vel;
double prop, integ, deriv;
double angle, lastangle = 0;
int prevMillis = 0;
int xj1Offset = 0, yj1Offset = 0, xj2Offset = 0, yj2Offset = 0, calibrateFlag = 0, prevComp = 0;

int xj1 = 0, yj1 = 0, xj2 = 0, yj2 = 0, pot1 = 0, pot2 = 0, pot3 = 0, pot4 = 0;  //analog values(serially received from remote);
int butt[16] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };               //digital values(serially received from remote);

uint8_t RX[16] = { 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100 };
int RX_range = 200, RX_raw = 255, RX_ad = 255, RX_count = 0;
uint8_t TX[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
int flag[16] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
uint8_t TX_raw = 200, TX_ad = 201, TX_flag = 0;

bool ps_setup() {
  UBRR3H = BAUDRATE >> 8;
  UBRR3L = BAUDRATE;
  UCSR3B = 0b10011000;  //enable RXEN TXEN
  UCSR3C = 0b00000110;
}

ISR(USART3_RX_vect) {
  RX_count = 1;
  RX_raw = UDR3;
  if ((RX_raw > 200) && (RX_raw < 255)) {
    RX_ad = RX_raw;
    if ((RX_raw > 230) && (RX_raw < 247)) {
      uint8_t r_temp0 = (RX_raw - 231);
      butt[r_temp0] = 1;
    }
  } else if ((RX_raw >= 0) && (RX_raw < 201)) {
    uint8_t r_temp1 = (RX_ad - 201);
    if (r_temp1 < 16) {
      RX[r_temp1] = RX_raw;
    }
  }
}

//READ DATA FROM CONTROLLER
bool ps_read() {
  RX_count = 0;
  xj1 = map(RX[0], 0, RX_range, (-pwm_range), pwm_range);
  yj1 = map(RX[1], 0, RX_range, pwm_range, (-pwm_range));
  xj2 = map(RX[2], 0, RX_range, (-pwm_range), pwm_range);
  yj2 = map(RX[3], 0, RX_range, pwm_range, (-pwm_range));
  pot1 = map(RX[4], 0, RX_range, 0, 255);
  pot2 = map(RX[5], 0, RX_range, 0, 255);

  if (butt[PS_START] == 1) {
    Serial.println("Start");
    butt[PS_START] = 0;
  }

  if (butt[PS_SELECT] == 1) {
    Serial.println("Select");
    butt[PS_SELECT] = 0;
  }

  if (butt[PS_UP] == 1) {
    Serial.println("Up");
    setpoint += 90;
    butt[PS_UP] = 0;
    
  }

  if (butt[PS_DOWN] == 1) {
    Serial.println("Down");
    setpoint -= 90;
    butt[PS_DOWN] = 0;
  }

  if (butt[PS_LEFT] == 1) {
    Serial.println("left");
    setpoint += 30;
    butt[PS_LEFT] = 0;
    
  }

  if (butt[PS_RIGHT] == 1) {
    Serial.println("right");
    setpoint -= 30;
    butt[PS_RIGHT] = 0;
  }

  if (butt[PS_SQUARE] == 1) {  // Motor shooter
    Serial.println("square");
    butt[PS_SQUARE] = 0;
  }

  if (butt[PS_CIRCLE] == 1) {
    Serial.println("circle");
    butt[PS_CIRCLE] = 0;
  }

  if (butt[PS_TRIANGLE] == 1) {
    Serial.println("triangle");
    butt[PS_TRIANGLE] = 0;
  }

  if (butt[PS_CROSS] == 1) {
    Serial.println("cross");
    butt[PS_CROSS] = 0;
  }

  if (butt[PS_L1] == 1) {
    Serial.println("L1");
    butt[PS_L1] = 0;
  }

  if (butt[PS_R1] == 1) {
    Serial.println("R1");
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
    Serial.println("R3");
    butt[PS_R3] = 0;
  }
}

void setup() {
  //put your setup code here, to run once:
  ps_setup();
  roboclaw.begin(115200);
  roboclaw2.begin(115200);
  Wire.begin();
  Serial.begin(9600);

  mpu.begin();
  mpu.setAddress(0x68);
  mpu.calcOffsets();
  Serial.println("Done!\n");
}

void loop() {
  //put your main code here, to run repeatedly:
  ps_read();
  mpu.update();
  PID();    //inv kine called inside PID
}
double PID() {
  angle = mpu.getAngleZ();
  Serial.print(angle);
  kp = 2;
  ki = 0.001;
  kd = 1;
  error = setpoint - angle;
  prop = error;
  ki += error;
  kd = error - prev;
  vel = (kp * prop) + (ki * integ) + (kd * deriv);

  if (vel < 0) vel = -vel;
  prev = error;

  if (lastangle != angle) {
   // Serial.print(angle);
    lastangle = angle;
  }
  inv_kine(vel,error);
}

void inv_kine(rot,err) {
  int z = rot;
  int x = map(xj1, -255, 255, -45000, 45000);
  int y = map(yj1, -255, 255, -45000, 45000);

  int v1 = 0.33*x + 0.57*y + 0.33*z;
  int v2 = -0.66*x + 0 + 0.33*z;
  int v3 = 0.33*x + -0.57*y + 0.33*z;

  if (err > 0) {
    roboclaw.DutyM1(128, -v1);
  roboclaw2.DutyM1(129, -v2); //facing towards battery
  roboclaw.DutyM2(129, -v3);
  }
  if (error < 0) {
    roboclaw.DutyM1(128, v1);
  roboclaw2.DutyM1(129, v2); //facing towards battery
  roboclaw.DutyM2(129, v3);
  }
  if (error == 0) {
    roboclaw.DutyM1(128, 0);
  roboclaw2.DutyM1(129, 0); //facing towards battery
  roboclaw.DutyM2(129, 0);
  }
  roboclaw.DutyM1(128, -v1);
  roboclaw2.DutyM1(129, -v2); //facing towards battery
  roboclaw.DutyM2(129, -v3);
}