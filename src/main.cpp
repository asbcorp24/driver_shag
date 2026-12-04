#include <Arduino.h>
#include <AccelStepper.h>
#include <util/atomic.h>
#include <stdio.h>

constexpr uint8_t RC=2, MODE=4, DIR=8, STEP=9;
constexpr long STEPS=1600;
constexpr float SPEED=1600, ACCEL=3200;
constexpr uint32_t TIMEOUT=100000;
volatile uint32_t rise=0, width=0, stamp=0;
volatile bool rising=false, received=false;
AccelStepper motor(AccelStepper::DRIVER, STEP, DIR, 0, 0, false);
bool mode=false, raw=false, armed=false;
uint32_t changed=0;
int lastPWM=-1;
constexpr uint8_t STATUS_LED=13;
constexpr uint32_t DEBUG_PERIOD=250;
uint32_t lastDebug=0, lastStep=0;
bool stepSeen=false;
const char* state="BOOT";
void capture() {
  uint32_t now=micros();
  if(digitalRead(RC)) { rise=now; rising=true; }
  else if(rising) { width=now-rise; stamp=now; received=true; rising=false; }
}
void hold() {
  motor.setCurrentPosition(motor.currentPosition());
  lastPWM=-1;
}
void setup() {
  pinMode(STATUS_LED,OUTPUT);
  digitalWrite(STATUS_LED,LOW);
  Serial.begin(115200);
  Serial.println(F("RC stepper ready: D2 RC, D4 MODE, D9 STEP, D8 DIR"));
  pinMode(RC,INPUT);
  pinMode(MODE,INPUT_PULLUP);
  digitalWrite(STEP,HIGH);
  digitalWrite(DIR,HIGH);
  motor.setPinsInverted(false,true,false);
  motor.enableOutputs();
  motor.setMaxSpeed(SPEED);
  motor.setAcceleration(ACCEL);
  motor.setMinPulseWidth(10);
  motor.setCurrentPosition(0);
  mode=raw=digitalRead(MODE)==LOW;
  changed=millis();
  attachInterrupt(digitalPinToInterrupt(RC),capture,CHANGE);
}
void control(uint32_t pwm, uint32_t last, bool seen) {
  bool next=digitalRead(MODE)==LOW;
  if(next!=raw) { raw=next; changed=millis(); armed=false; hold(); }
  if(millis()-changed<30) { state="SWITCH"; hold(); return; }
  if(mode!=raw) { mode=raw; armed=false; hold(); }
  if(!seen || micros()-last>TIMEOUT || pwm<800 || pwm>2000) {
    state=(!seen || micros()-last>TIMEOUT) ? "NO_RC" : "BAD_RC";
    hold(); armed=false; return;
  }
  if(!mode) {
    if(!armed) {
      if(pwm>=1400 && pwm<=1600) armed=true;
      state=armed ? "HOLD" : "WAIT_CENTER";
      hold(); return;
    }
    if(pwm>=1400 && pwm<=1600) { state="HOLD"; hold(); return; }
    // Continuous rotation with acceleration; stop immediately in neutral.
    long pos=motor.currentPosition();
    if(pos>100000000L || pos< -100000000L) {
      // Avoid overflow without silently losing the position reference.
      state="LIMIT"; hold(); armed=false; return;
    }
    state=pwm>1600 ? "FWD" : "REV";
    long target=pwm>1600 ? 110000000L : -110000000L;
    if(motor.targetPosition()!=target) motor.moveTo(target);
    motor.run();
  } else {
    if(pwm<1000) { state="BAD_RC"; hold(); return; }
    int p=(int)pwm;
    if(lastPWM<0 || abs(p-lastPWM)>=4 || ((p==1000 || p==2000) && p!=lastPWM)) {
      lastPWM=p;
      motor.moveTo(((long)(p-1000)*STEPS+500)/1000);
    }
    motor.run();
    state=motor.distanceToGo()==0 ? "HOLD" : "POSITION";
  }
}

void loop() {
  uint32_t pwm,last; bool seen;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { pwm=width; last=stamp; seen=received; }
  long before=motor.currentPosition();
  control(pwm,last,seen);
  uint32_t now=millis();
  if(motor.currentPosition()!=before) { lastStep=now; stepSeen=true; }
  bool fresh=seen && micros()-last<=TIMEOUT;
  bool valid=fresh && pwm>=(mode?1000UL:800UL) && pwm<=2000;
  bool moving=valid && stepSeen && now-lastStep<150 && motor.distanceToGo()!=0;
  digitalWrite(STATUS_LED, valid && ((now/(moving?100UL:500UL))%2)==0);
  static char line[96];
  static uint8_t pending=0, offset=0;
  if(now-lastDebug>=DEBUG_PERIOD && pending==0) {
    lastDebug=now;
    // Queue a snapshot; drain without blocking motor.run().
    int n=snprintf(line,sizeof(line),"RC=%lu %s M=%u %s P=%ld T=%ld V=%ld\n",
      (unsigned long)pwm, !fresh?"LOST":valid?"OK":"BAD",
      mode?2U:1U,state,motor.currentPosition(),motor.targetPosition(),(long)motor.speed());
    if(n>0 && n<(int)sizeof(line)) { pending=(uint8_t)n; offset=0; }
  }
  if(pending && Serial.availableForWrite()>0) {
    Serial.write((uint8_t)line[offset++]);
    if(offset==pending) pending=0;
  }
}
