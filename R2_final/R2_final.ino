// double kp = 0.000001;
// double ki = 0.0001;
// double kd = 1.7;

#include <RoboClaw.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <Servo.h>



//////////////////////////////////PID////////////////////////////////
int target = 0;
double output;
double integral = 0;
double proportional;
double derivative;
double error;
float currentangle = 0;
float lastangle;
float lastError = 0;
double piderror;


double kp = 0.8;
double ki = 0.05;
double kd = 2;
/////////////////////////////////PS_DIS/////////////////////////////

int count_RX = 0;
int rpwm = 6;

int len1 = 34;
int ren1 = 36; 

int lpwm = 7;
int ren2 = 45;
int len2 = 46;



////////////////////////////////FEEDER AND SHOOTER///////////////////////////////

Servo ESC; 
Servo ESCc;
int f = 0;
int m = 0;
int speedd = 1000;
int speed1 = 1000;

////////////////////////////////FOD///////////////////////////////

float theta;
float xx = 0,yy = 0;

/////////////////////////////////////////////////////////////



////////////////////////////ODOMETRY//////////////////////////
int EncAX = 2;
int EncBX = 4;
int EncAY = 3;
int EncBY = 5;
long countX = 0;
long countY = 0;
long lastcountX;
long lastcountY;
float X_distance;
float Y_distance;
float Xchange;
float Ychange;
float Xlastchange = 0;
float Ylastchange = 0;
float X_final = 0;
float Y_final = 0;
float theta_odo;
/////////////////////////////////////BTS//////////////////////////
int RPWM1 = 7;
//int LPWM1 = 6;
int REN1 = 45;
int LEN1 = 46;

int RPWM2 = 6;
//int LPWM2 = 6;
int REN2 = 34;
int LEN2 = 36;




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

RoboClaw roboclaw(&Serial2,10000);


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
    target -= 30; //clockwise 30 degree
    butt[PS_LEFT] = 0;
  }

  if (butt[PS_RIGHT] == 1){ 
    target += 30; //anticlockwise 30 degree
    butt[PS_RIGHT] = 0;
  }

  if (butt[PS_SQUARE] == 1){
    Serial.println("square");
    butt[PS_SQUARE] = 0;
  }

  if (butt[PS_CIRCLE] == 1){
    Serial.println("circle");
    f = 1;
    butt[PS_CIRCLE] = 0;
  }

  if (butt[PS_TRIANGLE] == 1){
    Serial.println("triangle");
    f = 0;
    m = 0;
    butt[PS_TRIANGLE] = 0;
  }

  if (butt[PS_CROSS] == 1){
    Serial.println("cross");
    f = 1;
    butt[PS_CROSS] = 0;
  }

  if (butt[PS_L1] == 1){
    Serial.println("L1");
    speedd= speedd+ 100;
    m = 1;
    butt[PS_L1] = 0;
  }

  if (butt[PS_R1] == 1){
    Serial.println("R1");
    speed1 = speed1 + 100;
    m = 1;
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
 



void RevRead1() {
  if (digitalRead(EncAX) != digitalRead(EncBX)){
    countX++;
  }
  else{
    countX--;
  }
}

void RevRead2() {
  if (digitalRead(EncAY) != digitalRead(EncBY)){
    countY++;
  }
  else{
    countY--;
  }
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
  }
  if(count_RX<=5){
    ps_read();
   // field_or(xj1,yj1);
    inv_kin(xx,yy,PID());
  }
}

//Inverse Kinematis code block
void inv_kin(float X, float Y, float Z){

  float z = map(Z,-255,255,-75000,75000); //maps value of output with range of speed of motors
  float x = map(X,-255,255,-70000,70000); //maps xj1 values to max speed of motors
  float y = map(Y,-255,255,-70000,70000); //maps yj1 values to max speed of motors

  float pi=3.1415926;
  float theta=(currentangle*(pi/180));

  x = x;
  y = y;

  xx = ((x * cos(theta)) - (y * sin(theta)));
  yy = ((x * sin(theta)) + (y * cos(theta)));


  int v1 = (0.33*xx) + (0.57*yy) + (0.33*z);
  int v2 = -(0.66*xx) + (0.33*z);
  int v3 = (0.33*xx) - (0.57*yy) + (0.33*z);

  roboclaw.DutyM2(128,-v3);
  roboclaw.DutyM1(129,v1);
  roboclaw.DutyM1(128,v2);
  
  Serial.print("v1 = ");
  Serial.print(v1);
  Serial.print(" || v2 = ");
  Serial.print(v2);
  Serial.print(" || v3 = ");
   Serial.print(v3);

  // Serial.print("|| end = ");
  // Serial.print(output);
  // Serial.print(" || MPU_status: ");
   Serial.print(currentangle);
   Serial.print(" || error = ");
   Serial.print(piderror);
   Serial.print(" || Z:");
   Serial.println(PID());

  
}
//

//PID application code block
double PID(){
  piderror = target - currentangle;

  integral += piderror;
  proportional = piderror;
  derivative = (piderror - lastError);
  output = (proportional*kp) + (integral*ki) + (derivative*kd); //PID equation

  if (output>255){
    output = 255;
  }
  if (output<-255){
    output = -255;
  }
  output = -output;
  return output; //returns speed of motors on which they should rotate to make drive stable on 0 degree error
}



void odometry(){
   if (countX != lastcountX){
    lastcountX = countX;
  }
  if (countY != lastcountY){
    lastcountY = countY;
  }

  X_distance = (countX * 0.5013761111);
  Y_distance = (countY * 0.5013761111);

  theta_odo = radians(mpu.getAngleZ());

  Xchange = (X_distance*cos(theta_odo))-(Y_distance*sin(theta_odo));
  Ychange = (X_distance*sin(theta_odo))+(Y_distance*cos(theta_odo));

  if(Xlastchange != Xchange){
    if (Xchange < Xlastchange){
      X_final = X_final - Xchange;
    }
    else{
      X_final = X_final + Xchange;
    }
    Xlastchange = Xchange;
  }

  if(Ylastchange != Ychange){
    if (Ychange < Ylastchange){
      Y_final = Y_final - Ychange;
    }
    else{
      Y_final = Y_final + Ychange;
    }
  Ylastchange = Ychange;
  }

  // Serial.print("||X:");
  // Serial.print(X_final);
  // Serial.print("||Y:");
  // Serial.print(Y_final);
  // Serial.print("||countX:");
  // Serial.print(countX);
  // Serial.print("||countY:");
  // Serial.print(countY);
  // Serial.print("||delX:");
  // Serial.print(Xchange);
  // Serial.print("||delY:");
  // Serial.print(Ychange);
  // Serial.print("||theta:");
  // Serial.println(theta_odo);

}

//Field Oriented Drive logic code block
void field_or(int X, int Y){
  float pi=3.1415926;
  float theta=(currentangle*(pi/180));

  //xj1 = -xj1;
  //yj1 = yj1;

  xx = ((xj1 * cos(theta)) - (yj1 * sin(theta)));
  yy = ((xj1 * sin(theta)) + (yj1 * cos(theta)));

}

void setup(){
  ps_setup();
  roboclaw.begin(115200);
  
  Wire.begin();
  Serial.begin(9600);

  byte status = mpu.begin();
  // Serial.print(F("MPU6050 status: "));
  // Serial.println(status);
  while(status!=0){ }
  mpu.setAddress(0x68);
  mpu.calcOffsets();



  pinMode(EncAX,INPUT);
  pinMode(EncBX,INPUT);
  attachInterrupt(digitalPinToInterrupt(EncAX), RevRead1 ,RISING);
  lastcountX=digitalRead(EncAX);

  pinMode(EncAY,INPUT);
  pinMode(EncBY,INPUT);
  attachInterrupt(digitalPinToInterrupt(EncAY), RevRead2 ,RISING);
  lastcountY=digitalRead(EncAY);

  Serial.println("BLDC starts");
  ESC.attach(8);
  ESC.writeMicroseconds(speedd);  
  ESCc.attach(9);
  ESCc.writeMicroseconds(speed1);

  pinMode(rpwm,OUTPUT);
  pinMode(ren1,OUTPUT);
  pinMode(len1,OUTPUT);
  pinMode(lpwm,OUTPUT);
  pinMode(len2,OUTPUT);
  pinMode(ren2,OUTPUT);
}

void loop(){
  mpu.update();
  currentangle = mpu.getAngleZ();
  ps_read();
  inv_kin(xj1,yj1,PID());
  //field_or(xx,yy);
  //dis_ps();
  //odometry();
  if(f > 0)
  {
    feeder();
  }
  if(m == 0)
  {
    stopmotorsss();
    speedd= 1000;
    speed1 = 1000;
  }

//  Serial.print("speed : ");Serial.print(speedd);
//  Serial.print("speed1 : ");Serial.print(speed1);
  
  motorsss();
}

void stopmotorsss()
{
  ESC.writeMicroseconds(1000);
  ESCc.writeMicroseconds(1000);
  analogWrite(rpwm, 0);
  
  digitalWrite(len1, LOW);
  digitalWrite(ren1, LOW);

  analogWrite(lpwm, 0);
  
  digitalWrite(len2, LOW);
  digitalWrite(ren2, LOW);
}

void motorsss()
{
  ESC.writeMicroseconds(speedd);
  ESCc.writeMicroseconds(speed1);
}

void feeder()
{
  analogWrite(rpwm, 175);
  
  digitalWrite(len1, LOW);
  digitalWrite(ren1, HIGH);

  analogWrite(lpwm, 175);
  
  digitalWrite(len2, LOW);
  digitalWrite(ren2, HIGH);
}
