//motor driver
int RPWM=5;
int LPWM=6;
int REN=7;
int LEN=8;
int motorspeed=0;

//encoder pins
int ena=2;
int enb=3;
long encoderpos=0;


// PID
int error=0;
int errorlast=0;
int output=0;
long target=10000;
void setup(){
Serial.begin(9600);
pinMode(RPWM,OUTPUT);
pinMode(LPWM,OUTPUT);
pinMode(REN,OUTPUT);
pinMode(LEN,OUTPUT);

}

void loop(){
// pehle encoder ka count lo
// setpoint aur us count se error nikalo
// error ko PID mein call karke output nikalo
// depending on output motor drive kar
error=target-encoderpos;
output=PID(error,errorlast);
motorDrive(output);
errorlast=error;
}

long PID(int x, int xlast){
int ki=1;
int kd=2;
int kp=3;
int deriv,integ,prop;
prop=x;
integ+=xlast;
deriv=(x-xlast);
output=kp*prop+ki*integ+kd*deriv;
return output;
}

void motorDrive(int speed){
if (speed>0){
  speed=map(speed,//low value,//high value,0,255)
  digitalWrite(REN,HIGH);
  digitalWrite(LEN,LOW);
  analogWrite(RPWM,speed);
  analogWrite(LPWM,speed);
}
else{
  speed=map(-speed,//low value,//high value,0,255)
  digitalWrite(LEN,HIGH);
  digitalWrite(REN,LOW);
  analogWrite(RPWM,-speed); 
  analogWrite(LPWM,-speed);
}
}