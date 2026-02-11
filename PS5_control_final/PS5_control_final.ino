#include <RoboClaw.h>
#include <Wire.h>
#include <MPU6050_light.h>
//////Feeder//////////////
int r_amp1 = 5;
int le_amp1 = 44;
int re_amp1 = 42;

int r_amp2 = 3;
int le_amp2 = 38;
int re_amp2 = 40;

int feed_up = 0;
int feed_down = 0;
/////PID///////////
int target = 0;
double output;

double integral = 0;
double proportional;
double derivative;

double error;

float currentangle = 0;
float lastangle;
float lastError = 0;

int count_RX = 0;

double kp = 2.1;
double ki = 0.001;
double kd = 0.99;

float theta;

double piderror;


int mode=1;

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

MPU6050 mpu(Wire);
RoboClaw roboclaw(&Serial1,10000);   //129
RoboClaw roboclaw2(&Serial2,10000);  //128

int prevMillis = 0;
int xj1Offset = 0, yj1Offset = 0, xj2Offset = 0, yj2Offset = 0, calib1rateFlag = 0, prevComp = 0;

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

ISR(USART3_RX_vect){
  RX_count = 1;
  RX_raw = UDR3;
  if ((RX_raw > 200) && (RX_raw < 255)){
    RX_ad = RX_raw;
    if ((RX_raw > 230) && (RX_raw < 247))
    {
      uint8_t r_temp0 = (RX_raw - 231);
      butt[r_temp0] = 1;
    }
  }
  else if ((RX_raw >= 0) && (RX_raw < 201)){
    uint8_t r_temp1 = (RX_ad - 201);
    if (r_temp1 < 16)
    {
      RX[r_temp1] = RX_raw;
    } 
  }
}

bool ps_read(){
  RX_count = 0;
  xj1 = map(RX[0], 0, RX_range, (-pwm_range), pwm_range);
  yj1 = map(RX[1], 0, RX_range, pwm_range, (-pwm_range));
  xj2 = map(RX[2], 0, RX_range, (-pwm_range), pwm_range);
  yj2 = map(RX[3], 0, RX_range, pwm_range, (-pwm_range));
  pot1= map(RX[4], 0, RX_range, 0, 255);
  pot2= map(RX[5], 0, RX_range, 0, 255);
  
  if (butt[PS_START] == 1){
    Serial.println("Start");
    butt[PS_START] = 0;
  }

  if (butt[PS_SELECT] == 1){
    Serial.println("Select");
    butt[PS_SELECT] = 0;
  }

  if (butt[PS_UP] == 1){
    target += 90; //clockwise 90 degree
    butt[PS_UP] = 0;
  }

  if (butt[PS_DOWN] == 1){
    target -= 90; //anticlockwise 90 degree
    butt[PS_DOWN] = 0;
  }

  if (butt[PS_LEFT] == 1){
    target += 30; //clockwise 30 degree
    butt[PS_LEFT] = 0;
  }

  if (butt[PS_RIGHT] == 1){ 
    target -= 30; //anticlockwise 30 degree
    butt[PS_RIGHT] = 0;
  }

  if (butt[PS_SQUARE] == 1){
    Serial.println("square");
    butt[PS_SQUARE] = 0;
  }

  if (butt[PS_CIRCLE] == 1){
    Serial.println("circle");
    butt[PS_CIRCLE] = 0;
  }

  if (butt[PS_TRIANGLE] == 1){
    //Feeder up
    if(mode==1){
    if (feed_up == 0){
      feed_down = 0;
      feed_up = 1;
    }
    else {
      feed_up = 0;
    }
    ball_up();
    butt[PS_TRIANGLE] = 0;
  }
  }
  if (butt[PS_CROSS] == 1){
    //Feeder down
    if(mode==1){
    if (feed_down == 0){
      feed_up = 0;
      feed_down = 1;
    }
    else {
      feed_down = 0;
    }
    ball_down();
    butt[PS_CROSS] = 0;
  }
  }
  if (butt[PS_L1] == 1){
    Serial.println("L1");
    butt[PS_L1] = 0;
  }

  if (butt[PS_R1] == 1){
    Serial.println("R1");
    butt[PS_R1] = 0;
  }

  if (butt[PS_L2] == 1){
    butt[PS_L2] = 0;
  }

  if (butt[PS_R2] == 1){
    butt[PS_R2] = 0;
  }

  if (butt[PS_L3] == 1){
    Serial.println("L3");
    butt[PS_L3] = 0;
  }

  if (butt[PS_R3] == 1){
    Serial.println("R3");
    butt[PS_R3] = 0;
  }
}
 

void setup(){
  ps_setup();
  roboclaw.begin(115200);
  roboclaw2.begin(115200);
  Wire.begin();
  Serial.begin(9600);

  pinMode(r_amp1,OUTPUT);
  //pinMode(l_amp1,OUTPUT);
  pinMode(re_amp1,OUTPUT);
  pinMode(le_amp1,OUTPUT);

  pinMode(r_amp2,OUTPUT);
  //pinMode(l_amp2,OUTPUT);
  pinMode(re_amp2,OUTPUT);
  pinMode(le_amp2,OUTPUT);

  byte status = mpu.begin();
  mpu.setAddress(0x68);
  mpu.calcOffsets();
}

void loop(){
  
  mpu.update();
  currentangle = mpu.getAngleZ();
  roboclaw2.DutyM2(128,-2000);
  roboclaw.DutyM2(129,2000);
  roboclaw2.DutyM1(128,2000);
//  ps_read();
//  inv_kin(-xj1,yj1,PID());
//
//  dis_ps();
}

//PS_disconnect code block
void dis_ps(){
  if(RX_count==0){count_RX++;}
  if(RX_count==1){count_RX=0;}
  if(count_RX>=5){
    xj1=0;
    yj1=0;
    inv_kin(0,0,0);
    Serial.println("PS disconnected");
    feed_up = 0;
    feed_down = 0;
  }
  if(count_RX<=5){
    ps_read();
    inv_kin(xj1,yj1,PID());
  }
}
//

//Inverse Kinematis code block
void inv_kin(float X, float Y, float Z){

  float z = map(Z,-255,255,-55000,55000); //maps value of output with range of speed of motors
  float x = map(X,-225,225,-65000,65000); //maps xj1 values to max speed of motors
  float y = map(Y,-225,225,-65000,65000); //maps yj1 values to max speed of motors

  //Field Oriented Drive logic code block
  float pi=3.1415926;
  float theta=(currentangle*(pi/180));

  float xx = ((x * cos(theta)) - (y * sin(theta)));
  float yy = ((x * sin(theta)) + (y * cos(theta)));
  //

  //inverse kinematics equation for each motor
  double v1 = (0.3333*z)-(0.66667*xx);
  double v2 = (0.3333*xx)-(0.57735*yy)+(0.3333*z); 
  double v3 = (0.3333*xx)+(0.57735*yy)+(0.3333*z);

  /*Serial.print("v1 = ");
  Serial.print(v1);
  Serial.print(" || v2 = ");
  Serial.print(v2);
  Serial.print(" || v3 = ");
  Serial.println(v3);*/

  /*Serial.print("end = ");
  Serial.print(output);
  Serial.print(" || target = ");
  Serial.print(target);
  Serial.print(" || current = ");
  Serial.print(currentangle);
  Serial.print(" || error = ");
  Serial.println(piderror);*/

  //Assigning motor speed to each motor as per roboclaw address
 roboclaw2.DutyM2(128,v2);
  roboclaw.DutyM2(129,-v1);
  roboclaw2.DutyM1(128,v3);
}
//

//PID application code block
double PID(){
  piderror = target - currentangle;

  integral += piderror;
  proportional = piderror;
  derivative = (piderror - lastError);
  output = (proportional*kp) + (integral*ki) + (derivative*kd); //PID equation

  if (output<-255){
    output = -255;
  }
  if (output>255){
    output = 255;
  }

  return output; //returns speed of motors on which they should rotate to make drive stable on 0 degree error
}
//

void ball_up(){
  if (feed_up == 1){
    digitalWrite(re_amp2,HIGH);
    digitalWrite(le_amp2,LOW);
    analogWrite(r_amp2,255);
    //analogWrite(l_amp2,255);
    digitalWrite(re_amp1,HIGH);
    digitalWrite(le_amp1,LOW);
    analogWrite(r_amp1,-255);
    //analogWrite(l_amp1,-255);
  }
  else {
    digitalWrite(re_amp2,LOW);
    digitalWrite(le_amp2,LOW);
    analogWrite(r_amp2,0);
   // analogWrite(l_amp2,0);
    digitalWrite(re_amp1,LOW);
    digitalWrite(le_amp1,LOW);
    analogWrite(r_amp1,0);
    //analogWrite(l_amp1,0)
  }
}

void ball_down(){
  if (feed_down == 1){
    digitalWrite(re_amp2,HIGH);
    digitalWrite(le_amp2,LOW);
    analogWrite(r_amp2,-255);
   // analogWrite(l_amp2,-255);
    digitalWrite(re_amp1,HIGH);
    digitalWrite(le_amp1,LOW);
    analogWrite(r_amp1,255);
    //analogWrite(l_amp1,255);
  }
  else {
    digitalWrite(re_amp2,LOW);
    digitalWrite(le_amp2,LOW);
    analogWrite(r_amp2,0);
    //analogWrite(l_amp2,0);
    digitalWrite(re_amp1,LOW);
    digitalWrite(le_amp1,LOW);
    analogWrite(r_amp1,0);
    //analogWrite(l_amp1,0)
  }
}

void mode_check(){
int x=xj2;
int y=yj2;
if(x>100){
  mode=1;
}
if(x<-100){
  mode=2;
}
else if(y>100){
  mode=3;
}
else if(y<-100){
  mode=4;
}
}
