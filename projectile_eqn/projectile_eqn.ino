#include <math.h>
int x;
int h;
double theta;
#define g=9.81;
#define pi=3.14;


//for bldc
int kv;
int duty;
int v_req;
int speed;
double num, den,vel;
int rpm;
int roller_d=0.170;
void setup() {
  // put your setup code here, to run once:

}


void loop() {
  // put your main code here, to run repeatedly:
// x aur h ka value lo 
num=g* pow(x,2);
den=(x*sin((pi/90)*theta)-(pow(h,2)*cos(theta*(pi/180))cos(theta*(pi/180))))
vel=sqrt(num/den)


rpm=((vel*60)/(pi*roller_d));

v_req= rpm/kv;
duty=(v_req/12)*100;
pwm=map(duty,0,255,0,2000);

analogWrite(esc,speed);
//write motor rpm on bts


}

