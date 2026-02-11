//Call ps_setup() in void setup()
//Call ps_read() in void loop()
#include <RoboClaw.h>
#include <Wire.h>
#include <MPU6050_light.h>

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

int curr = 0;
int diff = 0;
float endpoint = 0;
int u = 0;
int error = 0, prev = 0, sum = 0;


int count_RX=0;
MPU6050 mpu(Wire);
RoboClaw roboclaw(&Serial2, 10000);
RoboClaw roboclaw2(&Serial1, 10000);
int angle = 0;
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
    error = 0;

    endpoint = endpoint - 90;
    butt[PS_UP] = 0;
  }

  if (butt[PS_DOWN] == 1) {
    Serial.println("Down");
    endpoint = endpoint + 90;
    butt[PS_DOWN] = 0;
  }

  if (butt[PS_LEFT] == 1) {
    Serial.println("left");
    endpoint = endpoint + 30;
    butt[PS_LEFT] = 0;
  }

  if (butt[PS_RIGHT] == 1) {
    Serial.println("right");
    endpoint = endpoint - 30;
    butt[PS_RIGHT] = 0;
  }

  if (butt[PS_SQUARE] == 1) {
    Serial.println("square");
    endpoint = endpoint + 60;
    butt[PS_SQUARE] = 0;
  }

  if (butt[PS_CIRCLE] == 1) {
    Serial.println("circle");
    endpoint = endpoint - 60;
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
  ps_setup();
  roboclaw.begin(115200);
  roboclaw2.begin(115200);
  Wire.begin();
  Serial.begin(9600);
  Wire.begin();

  byte status = mpu.begin();
  mpu.setAddress(0x68);
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  while (status != 0) { } // stop everything if could not connect to MPU6050

  //Serial.println(F("Calculating offsets, do not move MPU6050"));
  //delay(1000);
  // mpu.upsideDownMounting = true; // uncomment this line if the MPU6050 is mounted upside-down
  mpu.calcOffsets(); // gyro and accelero
  //Serial.println("Done!\n");
}

void loop() {
  mpu.update();
  float currentangle=mpu.getAngleZ();
  ps_read();
  field_or();
  inv_kine();
  dis_ps();
  //motor();
}
/////////PS_disconnect code block/////////////////
void dis_ps(){
  if(RX_count==0){count_RX++;}
  if(RX_count==1){count_RX=0;}
  if(count_RX>=5){
    xj1=0;
    yj1=0;
    inv_kine();
    Serial.println("PS disconnected");
  }
  if(count_RX<=5){
    ps_read();
    field_or();
    inv_kine();
  }
}
////////////////////////////////////////////

/////////////////////inv_kine//////////////////
void inv_kine() {
  int z = PID();
  int x = 0;
  int y = 0;
  x = map(xj1, -255, 255, -45000, 45000);
  y = map(yj1, -255, 255, -45000, 45000);

  int v1 = 0.33 * x + 0.57 * y + 0.33 * z;
  int v2 = -0.66 * x + 0 + 0.33 * z;
  int v3 = 0.33 * x + -0.57 * y + 0.33 * z;

  roboclaw.DutyM1(128, -v1);
  roboclaw.DutyM2(128, v2);
  roboclaw2.DutyM2(129,-v3);
}
/////////////////////////////////////////////
////////////////////////field_or/////////////
void field_or(){
  float pi=3.1415926;
  float theta=(mpu.getAngleZ()*(pi/180));

  float yy = ((xj1 * cos(theta)) - (yj1 * sin(theta)));
  float xx = ((xj1 * sin(theta)) + (yj1 * cos(theta)));

  xj1 = xx;
  yj1 = yy;
}
//

double PID() {
  curr = mpu.getAngleZ();
  error = endpoint - curr;
  sum = sum + error;
  diff = error - prev;
  u = error * 2.1 + sum * 0.005 + diff * 1;
  // Serial.print(" | | u = "); Serial.print(u);
  //Serial.print("Unmapped u: "); Serial.print(u);
  u = map(u, -255, 255, -45000 , 45000);
  prev = error;
  Serial.print(" | | error = "); Serial.print(error);
  //Serial.print(" | | sum = "); Serial.print(sum);
  Serial.print(" | | curr = "); Serial.print(curr);
  //Serial.print(" | | xj1 = "); Serial.print(xj1);
  //Serial.print(" | | yj1 = "); Serial.println(yj1);
  Serial.print(" | | endpoint = "); Serial.println(endpoint);
  return u;
}


void motor() {
  roboclaw.DutyM1(128, 5000);
  roboclaw.DutyM2(128, -5000);
  roboclaw2.DutyM2(129, 5000);
}

//print the curr value and the error.. curr should increase and decrease alongside error.. 
