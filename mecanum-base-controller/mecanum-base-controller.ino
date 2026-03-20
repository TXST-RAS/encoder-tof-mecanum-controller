/*
  ============================================================
  Arduino Mega - 4 Wheel Mecanum PWM Control
  ============================================================
*/
 
#include <Encoder.h>
#include <Wire.h>
#include "Adafruit_VL53L0X.h"
 
// ============================================================
// TOF CONFIG
// ============================================================
#define BRAKE_TIME 100
 
#define XSHUT_1 52
#define XSHUT_2 53
#define XSHUT_4 46
 
#define LOX1_ADDRESS 0x30
#define LOX2_ADDRESS 0x31
#define LOX4_ADDRESS 0x33
 
Adafruit_VL53L0X lox1, lox2, lox4;
VL53L0X_RangingMeasurementData_t measure1, measure2, measure4;
 
int getReading(VL53L0X_RangingMeasurementData_t measure) {
  return (measure.RangeStatus != 4) ? measure.RangeMilliMeter : 8191;
}
 
// ============================================================
// USER CONFIG
// ============================================================
const double DEFAULT_SPEED = 0.9;
const int PWM_MAX = 255;
 
// 🔥 DRIFT CORRECTION (TUNE THESE)
double wheelScale[4] = {
  9.96,  // FL
  1.00,  // FR
  0.375,  // RL
  0.38   // RR
};
 
// ============================================================
// MOTOR PINS
// ============================================================
struct MotorPins { int pwm, in1, in2; };
 
MotorPins motorPins[4] = {
  {5, 26, 27},
  {6, 28, 29},
  {7, 30, 31},
  {8, 32, 33}
};
 
enum { W_FL, W_FR, W_RL, W_RR };
 
// ============================================================
// ENCODERS
// ============================================================
Encoder encFL(2,22);
Encoder encFR(3,23);
Encoder encRL(18,24);
Encoder encRR(19,25);
 
int encoderSign[4] = {1,-1,1,-1};
 
// ============================================================
// STATE
// ============================================================
double cmdVx=0, cmdVy=0, cmdWz=0;
 
enum Mode {
  IDLE, FORWARD, BACKWARD, LEFT, RIGHT, CW, CCW,
  F_TOF, L_TOF, R_TOF
};
 
Mode currentMode = IDLE;
 
long targetTicks = 0;
long targetTOFmm = 0;
 
// ============================================================
// HELPERS
// ============================================================
long readEnc(int w){
  if(w==W_FL) return encFL.read();
  if(w==W_FR) return encFR.read();
  if(w==W_RL) return encRL.read();
  return encRR.read();
}
 
void resetEncoders(){
  encFL.write(0); encFR.write(0);
  encRL.write(0); encRR.write(0);
}
 
long avgTicks(){
  return (abs(readEnc(0)*encoderSign[0]) +
          abs(readEnc(1)*encoderSign[1]) +
          abs(readEnc(2)*encoderSign[2]) +
          abs(readEnc(3)*encoderSign[3])) / 4;
}
 
// ============================================================
// MOTOR CONTROL
// ============================================================
void setMotor(int w, int pwm){
  pwm = constrain(pwm,-PWM_MAX,PWM_MAX);
  bool fwd = pwm>=0;
 
  digitalWrite(motorPins[w].in1, fwd);
  digitalWrite(motorPins[w].in2, !fwd);
  analogWrite(motorPins[w].pwm, abs(pwm));
}
 
void stopAll(){
  for(int i=0;i<4;i++){
    analogWrite(motorPins[i].pwm,0);
    digitalWrite(motorPins[i].in1,LOW);
    digitalWrite(motorPins[i].in2,LOW);
  }
}
 
// ============================================================
// PWM MECANUM MIXING
// ============================================================
void updatePWM(){
  double fl = cmdVx + cmdVy + cmdWz;
  double fr = cmdVx - cmdVy - cmdWz;
  double rl = cmdVx - cmdVy + cmdWz;
  double rr = cmdVx + cmdVy - cmdWz;
 
  double maxMag = max(max(max(abs(fl),abs(fr)),max(abs(rl),abs(rr))),1.0);
 
  fl/=maxMag; fr/=maxMag; rl/=maxMag; rr/=maxMag;
 
  int pwmFL = fl * PWM_MAX * wheelScale[W_FL];
  int pwmFR = fr * PWM_MAX * wheelScale[W_FR];
  int pwmRL = rl * PWM_MAX * wheelScale[W_RL];
  int pwmRR = rr * PWM_MAX * wheelScale[W_RR];
 
  // deadband
  if(abs(pwmFL)<30) pwmFL=0;
  if(abs(pwmFR)<30) pwmFR=0;
  if(abs(pwmRL)<30) pwmRL=0;
  if(abs(pwmRR)<30) pwmRR=0;
 
  setMotor(W_FL,pwmFL);
  setMotor(W_FR,pwmFR);
  setMotor(W_RL,pwmRL);
  setMotor(W_RR,pwmRR);
}
 
// ============================================================
// MOTION COMMANDS
// ============================================================
void fwd(double s){cmdVx=s;cmdVy=0;cmdWz=0;}
void back(double s){cmdVx=-s;cmdVy=0;cmdWz=0;}
void left(double s){cmdVx=0;cmdVy=-s;cmdWz=0;}
void right(double s){cmdVx=0;cmdVy=s;cmdWz=0;}
void cw(double s){cmdVx=0;cmdVy=0;cmdWz=s;}
void ccw(double s){cmdVx=0;cmdVy=0;cmdWz=-s;}
void stopMove(){cmdVx=cmdVy=cmdWz=0;}
 
// ============================================================
// BRAKE
// ============================================================
void brakeStop(){
  cmdVx*=-1; cmdVy*=-1; cmdWz*=-1;
  updatePWM();
  delay(BRAKE_TIME);
  stopMove();
  stopAll();
  resetEncoders();
}
 
// ============================================================
// MOTION PROCESS
// ============================================================
void processMotion(){
 
  if(currentMode==IDLE) return;
 
  if(currentMode==F_TOF){
    lox1.rangingTest(&measure1,false);
    if(getReading(measure1)<=targetTOFmm){
      brakeStop(); currentMode=IDLE; Serial.println("done");
    } else fwd(DEFAULT_SPEED);
    return;
  }
 
  if(currentMode==L_TOF){
    lox2.rangingTest(&measure2,false);
    if(getReading(measure2)<=targetTOFmm){
      brakeStop(); currentMode=IDLE; Serial.println("done");
    } else left(DEFAULT_SPEED);
    return;
  }
 
  if(currentMode==R_TOF){
    lox4.rangingTest(&measure4,false);
    if(getReading(measure4)<=targetTOFmm){
      brakeStop(); currentMode=IDLE; Serial.println("done");
    } else right(DEFAULT_SPEED);
    return;
  }
 
  if(avgTicks()>=targetTicks){
    brakeStop(); currentMode=IDLE; Serial.println("done");
    return;
  }
 
  if(currentMode==FORWARD) fwd(DEFAULT_SPEED);
  if(currentMode==BACKWARD) back(DEFAULT_SPEED);
  if(currentMode==LEFT) left(DEFAULT_SPEED);
  if(currentMode==RIGHT) right(DEFAULT_SPEED);
  if(currentMode==CW) cw(DEFAULT_SPEED);
  if(currentMode==CCW) ccw(DEFAULT_SPEED);
}
 
// ============================================================
// SERIAL
// ============================================================
void handleSerial(){
  if(!Serial.available()) return;
 
  String line = Serial.readStringUntil('\n');
  line.trim();
  line.toUpperCase();
 
  if(line=="S"){stopMove();stopAll();currentMode=IDLE;return;}
  if(line=="Z"){resetEncoders();return;}
 
  char cmd[16]; long val;
  if(sscanf(line.c_str(),"%s %ld",cmd,&val)!=2) return;
 
  resetEncoders();
 
  if(strcmp(cmd,"F")==0){targetTicks=val;currentMode=FORWARD;}
  else if(strcmp(cmd,"B")==0){targetTicks=val;currentMode=BACKWARD;}
  else if(strcmp(cmd,"L")==0){targetTicks=val;currentMode=LEFT;}
  else if(strcmp(cmd,"R")==0){targetTicks=val;currentMode=RIGHT;}
  else if(strcmp(cmd,"CW")==0){targetTicks=val;currentMode=CW;}
  else if(strcmp(cmd,"CCW")==0){targetTicks=val;currentMode=CCW;}
  else if(strcmp(cmd,"FTOF")==0){targetTOFmm=val;currentMode=F_TOF;}
  else if(strcmp(cmd,"LTOF")==0){targetTOFmm=val;currentMode=L_TOF;}
  else if(strcmp(cmd,"RTOF")==0){targetTOFmm=val;currentMode=R_TOF;}
}
 
// ============================================================
// SETUP
// ============================================================
void setup(){
  Serial.begin(115200);
  Wire.begin();
 
  pinMode(XSHUT_1,OUTPUT);
  pinMode(XSHUT_2,OUTPUT);
  pinMode(XSHUT_4,OUTPUT);
 
  digitalWrite(XSHUT_1,LOW);
  digitalWrite(XSHUT_2,LOW);
  digitalWrite(XSHUT_4,LOW);
  delay(50);
 
  digitalWrite(XSHUT_1,HIGH); delay(50);
  lox1.begin(LOX1_ADDRESS,false,&Wire);
 
  digitalWrite(XSHUT_2,HIGH); delay(50);
  lox2.begin(LOX2_ADDRESS,false,&Wire);
 
  digitalWrite(XSHUT_4,HIGH); delay(50);
  lox4.begin(LOX4_ADDRESS,false,&Wire);
 
  for(int i=0;i<4;i++){
    pinMode(motorPins[i].pwm,OUTPUT);
    pinMode(motorPins[i].in1,OUTPUT);
    pinMode(motorPins[i].in2,OUTPUT);
  }
 
  resetEncoders();
 
  Serial.println("Ready To Win!");
}
 
// ============================================================
// LOOP
// ============================================================
void loop(){
  handleSerial();
  processMotion();
  updatePWM();
}