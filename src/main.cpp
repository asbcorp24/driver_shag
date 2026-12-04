#include <Arduino.h>
#include <AccelStepper.h>
#include <util/atomic.h>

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
void loop() {
  uint32_t pwm,last; bool seen;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { pwm=width; last=stamp; seen=received; }
  bool next=digitalRead(MODE)==LOW;
  if(next!=raw) { raw=next; changed=millis(); armed=false; hold(); }
  if(millis()-changed<30) { hold(); return; }
  if(mode!=raw) { mode=raw; armed=false; hold(); }
  if(!seen || micros()-last>TIMEOUT || pwm<800 || pwm>2000) {
    hold(); armed=false; return;
  }
  if(!mode) {
    if(!armed) {
      if(pwm>=1400 && pwm<=1600) armed=true;
      hold(); return;
    }
    if(pwm>=1400 && pwm<=1600) { hold(); return; }
    // Continuous rotation with acceleration; stop immediately in neutral.
    long pos=motor.currentPosition();
    if(pos>100000000L || pos< -100000000L) {
      // Avoid overflow without silently losing the position reference.
      hold(); armed=false; return;
    }
    long target=pwm>1600 ? 110000000L : -110000000L;
    if(motor.targetPosition()!=target) motor.moveTo(target);
    motor.run();
  } else {
    if(pwm<1000) { hold(); return; }
    int p=(int)pwm;
    if(lastPWM<0 || abs(p-lastPWM)>=4 || ((p==1000 || p==2000) && p!=lastPWM)) {
      lastPWM=p;
      motor.moveTo(((long)(p-1000)*STEPS+500)/1000);
    }
    motor.run();
  }
}
