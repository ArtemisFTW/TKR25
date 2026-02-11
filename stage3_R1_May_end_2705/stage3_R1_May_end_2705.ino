#include <RoboClaw.h>
#include <MPU6050_light.h>
#include "Wire.h"
#include <Servo.h>

#define BAUD 9600
#define BAUDRATE  ((F_CPU/(BAUD*16UL)-1))
#define pwm_range 255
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

////roboclaw address and objects/////////
RoboClaw roboclaw(&Serial1, 10000);
RoboClaw roboclaw2(&Serial2, 10000);

#define address1 130
#define address2 129

//130 115200 serial1
//129 38400 serial 2
/////////////////////////////////////////

//////////variable for PID///////////////
float kp=8;//3.3 for ninty 
float kd=15.9;//10.9 for ninty
const float ki=0.006;
float e1=0;
float endpoint=0;
float e2=0;
float sum=0;
float diff=0;
float output=0;
//////////////////////////////////////////

//////////ps disconnet variables/////////
int counter=0;
int limit=15;
bool disconnect_check=true;
/////////////////////////////////////////

///////define the modes for the bot//////
bool mode1=false; // when xj2 is positive
bool mode2=false; // when xj2 is negative
bool mode3=false; // when yj1 is positive
bool mode4=false; // when yj2 is negative
//////////////////////////////////////////

//////////////feeder pins and flags///////
#define r_en1 46
#define l_en1 45
#define pwm1 7

#define r_en2 34
#define l_en2 36
#define pwm2 6

#define fUp 0
#define fDown 1

#define IR 0

bool ballPresent=true;
bool buttonPressed=false;
bool feeder_check[2]={false, false};

int pwm_val=190;
//////////////////////////////////////////

///////////shooter six-wheel pins////////////
Servo esc_bottom;
Servo esc_top;

#define escPin_bottom 8
#define escPin_top 9

int flywheel=1000;
int rollers=1000;

bool shootFlag=false;

/////////////////////////////////////////////

////////shooter 2D array////////////////////
                         // 1    2    3     4    5   6    7    8
int flywheelSpeed[14][8]={(0,    0,   0,    0,   0,  0,   0,   0), //1
                          (0,    0,   0,    0,   0,  0,   0,   0), //2
                          (0,    0,   0,    0,   0,  0,   0,   0), //3
                          (0,    0,   0,    0,   0,  0,   0,   0), //4
                          (0,    0,   0, 1090,   0,  0,   0,   0), //5
                          (0,    0,   0, 1090, 1130, 1060,   0,   1090), //6
                          (0,    0,   0, 1090,   0, 1060, 1070,   1090), //7
                          (0,    0,   0,    0,   0,  0,   0,   0), //8
                          (0,    0,   0,    0,   0,  0,   0,   0), //9
                          (1000,1000,1000,1000,1000,1000,1000,1000), //10
                          (1000,1000,1000,1000,1000,1000,1000,1000), //11
                          (1000,1000,1000,1000,1000,1000,1000,1000), //12
                          (1000,1000,1000,1000,1000,1000,1000,1000), //13
                          (1000,1000,1000,1000,1000,1000,1000,1000), //14
                          (1000,1000,1000,1000,1000,1000,1000,1000),}; //15

                        // 1    2    3     4     5   6    7    8
int rollersSpeed[14][8]={ (0,    0,   0,    0,   0,  0,   0,   0), //1
                          (0,    0,   0,    0,   0,  0,   0,   0), //2
                          (0,    0,   0,    0,   0,  0,   0,   0), //3
                          (0,    0,   0,    0,   0,  0,   0,   0), //4
                          (0,    0,   0, 1130,   0,  0,   0,   0), //5
                          (0,    0,   0, 1090, 1090, 1040,   0,   1090), //6
                          (0,    0,   0, 1080,   0, 1090, 1090,   1100), //7
                          (0,    0,   0,    0,   0,  0,   0,   0), //8
                          (0,    0,   0,    0,   0,  0,   0,   0), //9
                          (1000,1000,1000,1000,1000,1000,1000,1000), //10
                          (1000,1000,1000,1000,1000,1000,1000,1000), //11
                          (1000,1000,1000,1000,1000,1000,1000,1000), //12
                          (1000,1000,1000,1000,1000,1000,1000,1000), //13
                          (1000,1000,1000,1000,1000,1000,1000,1000), //14
                          (1000,1000,1000,1000,1000,1000,1000,1000),}; //15
////////////////////////////////////////////////////////


//////////odometery variable////////////////////////////
const int x_interrupt=3;
const int x_pin=29;
const int y_interrupt=2;
const int y_pin=27;

float X_dis=0;
float Y_dis=0;

int x_count=0;
int y_count=0;
////////////////////////////////////////////////////////


bool shoot_check=false;

void(* resetFunc) (void) = 0;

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

//READ DATA FROM CONTROLLER
bool ps_read() {
  RX_count = 0;
  xj1 = map(RX[0], 0, RX_range, (-pwm_range), pwm_range);
  yj1 = map(RX[1], 0, RX_range, pwm_range, (-pwm_range));
  xj2 = map(RX[2], 0, RX_range, (-pwm_range), pwm_range);
  yj2 = map(RX[3], 0, RX_range, pwm_range, (-pwm_range));
  pot1= map(RX[4], 0, RX_range, 0, 255);
  pot2= map(RX[5], 0, RX_range, 0, 255);
  
  if(xj1>-70 && xj1<70){xj1=0;}
  if(yj1>-70 && yj1<70){yj1=0;}
  
  if (butt[PS_START] == 1)
  {
    Serial.println("Start");
    endpoint=bot_alignment_wrt_basket(X_dis, Y_dis);
    butt[PS_START] = 0;
  }
  if (butt[PS_SELECT] == 1)
  {
    Serial.println("Select");
    if(mode4==true){
      resetFunc();
    }
    butt[PS_SELECT] = 0;
  }
  if (butt[PS_UP] == 1)
  {
    Serial.println("Up");
    kp=3.3;
    kd=10.9;
    endpoint=endpoint-90;
    butt[PS_UP] = 0;
  }
  if (butt[PS_DOWN] == 1)
  {
    Serial.println("Down");
    kp=3.3;
    kd=10.9;
    endpoint=endpoint+90;
    butt[PS_DOWN] = 0;
  }
  if (butt[PS_LEFT] == 1)
  {
    Serial.println("left");
    kp=8;
    kd=15.9;
    endpoint=endpoint+5;
    butt[PS_LEFT] = 0;
  }
  if (butt[PS_RIGHT] == 1)
  {
    Serial.println("right");
    kp=8;
    kd=15.9;
    endpoint=endpoint-5;
    butt[PS_RIGHT] = 0;
  }
  if (butt[PS_SQUARE] == 1)
  {
    Serial.println("square");
    if(mode1==true){
    flywheel=flywheel-10;
    esc_top.writeMicroseconds(flywheel);
    }
    butt[PS_SQUARE] = 0;
  }
  if (butt[PS_CIRCLE] == 1)
  {
    Serial.println("circle");
    if(mode1==true){
      flywheel=flywheel+10;
      esc_top.writeMicroseconds(flywheel);
    }
    butt[PS_CIRCLE] = 0;
  }
  if (butt[PS_TRIANGLE] == 1)
  {
    Serial.println("triangle");
    if(mode1==true){
      if(feeder_check[fUp]==false){
        feeder_control(0);
        feeder_check[fUp]=true;
        feeder_check[fDown]=false;
        buttonPressed=true;
      }
      else{
        feeder_control(2);
        feeder_check[fUp]=false;
        feeder_check[fDown]=false;
      }
    }

    if(mode2==true){
      shoot(true);
    }
    if(mode3==true){
      shoot(false);
    }
    butt[PS_TRIANGLE] = 0;
  }
  if (butt[PS_CROSS] == 1)
  {
    Serial.println("cross");
    if(mode1==true){
      if(feeder_check[fDown]==false){
        feeder_control(1);
        feeder_check[fDown]=true;
        feeder_check[fUp]=false;
      }
      else{
        feeder_control(2);
        feeder_check[fDown]=false;
        feeder_check[fUp]=false;
      }
    }
    butt[PS_CROSS] = 0;
  }
  if (butt[PS_L1] == 1)
  {
    Serial.println("L1");
    if(mode1==true){
      rollers=rollers-10;
      esc_bottom.writeMicroseconds(rollers);
    }
    butt[PS_L1] = 0;
  }
  if (butt[PS_R1] == 1)
  {
    Serial.println("R1");  
    if(mode1==true){
      rollers=rollers+10;
      esc_bottom.writeMicroseconds(rollers);
    }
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
    if(shootFlag==false){
    esc_bottom.writeMicroseconds(1000);
    esc_top.writeMicroseconds(1000);
    feeder_control(2);
    shootFlag=true;
    }
    else{
      esc_bottom.writeMicroseconds(rollers);
      esc_top.writeMicroseconds(flywheel);
      feeder_control(0);
      shootFlag=false;
    }
    butt[PS_R3] = 0;
  }
}

//////////////////odometry function/////////////////////////////////////////
void shaft_moved_y(){
  if(digitalRead(y_pin)==1){y_count--;}
  else {y_count++;}
}

void shaft_moved_x(){
  if(digitalRead(x_pin)==0){x_count++;}
  else {x_count--;}
}

void odometry(){
  float theta=angle()*0.0174533;
  
  X_dis=x_count*cos(theta) -y_count*sin(theta);
  Y_dis=x_count*sin(theta) + y_count*cos(theta);
  
  X_dis=(X_dis/360)*188.4954;
  Y_dis=(Y_dis/360)*188.4954;

/* Serial.print(x_count);Serial.print(" || ");
 Serial.print(y_count);Serial.print(" || ");
 Serial.print(X_dis);Serial.print(" || ");
 Serial.print(Y_dis);Serial.print(" || ");
 Serial.print(angle());Serial.print( " || ");
 Serial.print(bot_alignment_wrt_basket(X_dis, Y_dis));
 Serial.println();*/
}

///////////////////////////////////////////////////////////


////////////////to check the mode///////////////////////
void mode_check(){
  if(xj2>180){ mode1=true;  mode2=false;mode3=false;mode4=false; Serial.println("mode1 on");rollers=1000;flywheel=1000;}
  if(xj2<-180){mode1=false; mode2=true; mode3=false; mode4=false;Serial.println("mode2 on");}//
  if(yj2>180){ mode1=false; mode2=false; mode3=true; mode4=false;Serial.println("mode3 on");}
  if(yj2<-180){mode1=false; mode2=false; mode3=false; mode4=true;Serial.println("mode4 on");}
}
//////////////////////////////////////////////////


///////////////////////////////////////////////////////////
float pid_drive(){
  float proportional, derivative, intergral;
  e2=endpoint-angle();
  proportional= (kp*e2);
  diff=e2-e1;
  sum=sum+e2;
  derivative= kd*diff;
  intergral=ki*sum;
  output= proportional + derivative + intergral;
  e1=e2;  
  return output;
}
///////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////
void inverse_kinematics(float X, float Y, float Z ){
  X=X*0.4;
  Y=Y*0.4;
  int maxSpeed=32000;
  //Z=-Z;
  X=map(X,-255,255,-50000,50000);
  Y=map(Y,-255,255,-50000,50000);
  Z=map(Z,-200,200,-40000,40000);
  if(Z>32000){Z=32000;}
  if(Z<-32000){Z=-32000;}
  
  
  float v1=(-0.333*X)+(0.577*Y)+(0.333*Z);
  float v2=(0.666*X)+(0*Y)+(0.333*Z);
  float v3=(-0.333*X)+(-0.577*Y)+(0.333*Z);

  if(v1>maxSpeed){v1=maxSpeed;}
  if(v2>maxSpeed){v2=maxSpeed;}
  if(v3>maxSpeed){v3=maxSpeed;}
  if(v1<-maxSpeed){v1=-maxSpeed;}
  if(v2<-maxSpeed){v2=-maxSpeed;}
  if(v3<-maxSpeed){v3=-maxSpeed;}
  
  roboclaw2.DutyM1(address2, v2); //right
 roboclaw.DutyM1(address1, -v1);
  roboclaw.DutyM2(address1, v3);
  } 
///////////////////////////////////////////////////////////


////////////////field oriented drive////////////////////////
void fod(){  
  float pi=3.1415926;
  float angle1=(angle())*(pi/180);
  float temp=yj1*cos(angle1) + -xj1*sin(angle1);
  float temp2=yj1*sin(angle1)+ xj1*cos(angle1);
  yj1=temp;
  xj1=temp2;
}
/////////////////////////////////////////////////////////////

///////////////////getting angle/////////////////////////////////
float angle() {
  mpu.update();
  float angle_z = mpu.getAngleZ();
 // Serial.println(angle_z);
  return angle_z;
}
///////////////////////////////////////////////////////////////////


//////feeder direction and speed control function////////////
void feeder_control(int a){
  if(mode1==true || mode2==true || mode3==true){//only accessible when mode1 is active
    if(a==0){
      Serial.println("Feeder going up");
      bts_control(l_en1, r_en1, pwm1, pwm_val);//feeder to go up
      bts_control(l_en2, r_en2, pwm2, pwm_val);
    }
    else if(a==1){
      Serial.println("Feeder going down");
      bts_control(r_en1, l_en1, pwm1, pwm_val);//feeder to go down
      bts_control(r_en2, l_en2, pwm2, pwm_val);
    }
    else if(a==3){
      bts_control(l_en1, r_en1, pwm1, pwm_val);//feeder to go up
      bts_control(r_en2, l_en2, pwm2, pwm_val);
    }
    else{
      Serial.println("Feeder stopped");
      bts_control(r_en1, l_en1, pwm1, 0);//feeder stop
      bts_control(r_en2, l_en2, pwm2, 0);
    }
  }
}
//////////////////////////////////////////////////////////////

float bot_alignment_wrt_basket(float x,  float y){
  float temp_x=4000-x;
  float temp_y=15000-y;
  float angle_to_change=atan(temp_y/temp_x);
  angle_to_change=angle_to_change*(180/3.14159265);
  return angle_to_change-90;
}

//////////////////////////////////////////////////////////////
void bts_control(int a, int b, int c, int d){
  digitalWrite(a, HIGH);
  digitalWrite(b, LOW);
  analogWrite(c, d);
}
/////////////////////////////////////////////////////////////////


void ir_read(){
  if(digitalRead(IR)==LOW && ballPresent==true && buttonPressed==true){
    Serial.println("ball present");
    feeder_control(2);
    feeder_check[fUp]=false;
    feeder_check[fDown]=false;
    ballPresent=false;
    buttonPressed=false;
  }
  else if(digitalRead(IR)==LOW && ballPresent==false && buttonPressed==true){
    ballPresent=true;
    buttonPressed=false;
  }
  else{}
}

void shoot(bool flag){
  if(flag==true){
  feeder_control(0);
  esc_top.writeMicroseconds(1100);
  esc_bottom.writeMicroseconds(1050);
  }
  else if(flag==false){
    feeder_control(2);
    esc_top.writeMicroseconds(1000);
    esc_bottom.writeMicroseconds(1000);
  }
  else{}
}



///////////////disconnect code/////////////////////
void ps_disconnect(){
    if(RX_count==0){counter++;}
    if(RX_count==1){counter=0;disconnect_check=false;}
    if(counter>=30){
    Serial.println("PS disconnected");
    disconnect_check=true;
    xj1=0;
    yj1=0;
    inverse_kinematics(0,0,0);
    roboclaw.DutyM1(address2, 0);
    feeder_control(2);
    esc_top.writeMicroseconds(1000);
    esc_bottom.writeMicroseconds(1000);
    Serial.println("PS disconnected");
  }
}
////////////////////////////////////////////////////////////////


void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Serial.println("code in setup");
  
  Wire.begin();
  mpu.setAddress(0x68);
  byte status = mpu.begin();
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  while(status!=0){Serial.println("gyro failing");}
  delay(1000);
  mpu.calcOffsets();
  Serial.println("Hello");
  roboclaw.begin(115200);
  roboclaw2.begin(115200);
  ps_setup();

  attachInterrupt(digitalPinToInterrupt(y_interrupt),shaft_moved_y, RISING);
  attachInterrupt(digitalPinToInterrupt(x_interrupt),shaft_moved_x, RISING);
  
  pinMode(y_interrupt, INPUT_PULLUP);
  pinMode(x_interrupt, INPUT_PULLUP);
  pinMode(x_pin ,INPUT_PULLUP);
  pinMode(y_pin ,INPUT_PULLUP);


  pinMode(r_en1, OUTPUT);
  pinMode(l_en1, OUTPUT);
  pinMode(pwm1, OUTPUT);
  
  pinMode(r_en2, OUTPUT);
  pinMode(l_en2, OUTPUT);
  pinMode(pwm2, OUTPUT);

  pinMode(IR, INPUT);

  
  esc_top.attach(escPin_top, 1000, 2000);
  esc_bottom.attach(escPin_bottom, 1000, 2000);
  
  esc_top.writeMicroseconds(1000);
  esc_bottom.writeMicroseconds(1000);
  delay(3000);
  
}

void loop() {
  // put your main code here, to run repeatedly:
  ps_disconnect();
  
  if(disconnect_check==false)
  {
  ps_read();
  fod();
  odometry();
  mode_check();
 // ir_read();
  inverse_kinematics(xj1,yj1,pid_drive());
  //Serial.println(digitalRead(IR));
  Serial.print(flywheel);Serial.print(" || ");
  Serial.print(rollers);Serial.print(" || ");
  Serial.print(angle());
  Serial.println();
  
  }
  
}
