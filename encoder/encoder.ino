int EncAX = 2;
int EncBX = 3;
int EncAY = 18;
int EncBY = 21;
volatile int countX = 0;
volatile int countY = 0;
volatile int lastcountX = false;
volatile int lastcountY = false;


void RevRead1() {
  if (digitalRead(EncAX) != digitalRead(EncBX)) {
    countX++;
  }
  else {
    countX--;
  }
}
void RevRead2() {
  if (digitalRead(EncAY) != digitalRead(EncBY)) {
    countY++;
  }
  else {
    countY--;
  }
}
void setup() {
  Serial.begin(9600);
  pinMode(EncAX, INPUT_PULLUP);
  pinMode(EncBX, INPUT_PULLUP);
  pinMode(EncAY, INPUT_PULLUP);
  pinMode(EncBY, INPUT_PULLUP);
  lastcountX = digitalRead(EncAX);
  lastcountY = digitalRead(EncAY);
  attachInterrupt(digitalPinToInterrupt(EncAX), RevRead1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EncAY), RevRead2, CHANGE);
}

void loop() {
  if (countX != lastcountX) {
    lastcountX = countX;
  }
  if (countY != lastcountY) {
    lastcountY = countY;
  }
  Serial.print("X: ");Serial.print(countX);
  Serial.print(" || Y: ");Serial.println(countY);
}
