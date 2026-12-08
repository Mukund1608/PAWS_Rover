// Classic ESP32 Dev Module / Arduino-ESP32 3.x.
// Classic ESP32 uses GPIO23 for the replacement servo. Verify left/right response after flashing.
#include <Arduino.h>
#include <Wire.h>
#include "src/SparkFun_BMI270_Arduino_Library.h"
#include "bmi270_mount.h"
#include <esp_task_wdt.h>
#include <math.h>
#include <WiFi.h>
// Select by chip target; never use ESP32-S3 wiring on a classic ESP32.
#if CONFIG_IDF_TARGET_ESP32
constexpr int ESC=25,SERVO=23,TRIG=14,ECHO=34;
constexpr int STEERING_PWM_SIGN=-1;
constexpr int IMU_SDA=21,IMU_SCL=22;
constexpr int PI_RX=3,PI_TX=1;
HardwareSerial &piSerial=Serial0; // Shared ROM programming and rover UART0.
#else
constexpr int ESC=15,SERVO=16,TRIG=5,ECHO=4;
constexpr int STEERING_PWM_SIGN=-1;
constexpr int IMU_SDA=7,IMU_SCL=6;
constexpr int PI_RX=44,PI_TX=43;
HardwareSerial &piSerial=Serial0;
#endif
constexpr int PUMP=15;
static_assert(PUMP!=ESC&&PUMP!=SERVO,"Pump conflicts with motor PWM pins");
bool pumpOn=false;uint32_t pumpAt=0;
void setPump(bool on){pumpOn=on;digitalWrite(PUMP,on?HIGH:LOW);}
constexpr int PWM_BITS=14;
constexpr uint32_t PWM_PERIOD_COUNTS=1UL<<PWM_BITS;
bool allowNoEcho=false;
bool accelAvailable=false,sonarValid=false,manualSonarBypass=false;
uint32_t sonarAt=0,sensorAt=0,commandAt=0;
double distanceCm=0;float throttle=0,steering=0;
uint8_t accelReadFailures=0;
BMI270 imu;
float gyroDps[3] = {};
float yawDeg = 0;
bool yawReady = false;
bool yawInvalidated = false;
bool yawSampled = false;
uint32_t yawSampleAt = 0;
float previousYawRate = 0;
constexpr uint32_t YAW_MAX_GAP_MS = 100;

// Temporary timing capture. Emit one line after the heading timeout.
struct YawTiming {
    uint32_t gapUs = 0;
    uint32_t escUs = 0;
    uint32_t steeringUs = 0;
    uint32_t gyroReadUs = 0;
    uint32_t pwmWrites = 0;
    uint32_t gyroErrors = 0;
};
YawTiming yawTiming, expiredYawTiming;
uint32_t yawSampleUs = 0;
bool yawTimingPending = false;
uint32_t accelAt=0,accelPoll=0,accelProbeAt=0;
float accelMps2[3]={0,0,0};
bool writeChangedPwm(int pin, uint32_t duty, uint32_t &appliedDuty, uint32_t &longestUs) {
 if(duty==appliedDuty)return false;
 const uint32_t started=micros();
 const bool written=ledcWrite(pin,duty);
 const uint32_t elapsed=micros()-started;
 if(elapsed>longestUs)longestUs=elapsed;
 if(written)appliedDuty=duty;
 return true;
}
void outputs(float t,float s){
 throttle=constrain(t,-.2f,.2f);steering=constrain(s,-30.f,30.f);
 int escUs=1500+lround(throttle*500),servoUs=1500+STEERING_PWM_SIGN*lround(steering/30*250);
 const uint32_t escDuty=lround(escUs*PWM_PERIOD_COUNTS/20000.0);
 const uint32_t steeringDuty=lround(servoUs*PWM_PERIOD_COUNTS/20000.0);
 // Force the initial neutral write after attaching both PWM channels.
 static uint32_t appliedEscDuty=UINT32_MAX, appliedSteeringDuty=UINT32_MAX;
 const bool wroteEsc=writeChangedPwm(ESC,escDuty,appliedEscDuty,yawTiming.escUs);
 const bool wroteSteering=writeChangedPwm(SERVO,steeringDuty,appliedSteeringDuty,yawTiming.steeringUs);
 if(wroteEsc||wroteSteering)++yawTiming.pwmWrites;
}
void stopRover(){setPump(false);manualSonarBypass=false;allowNoEcho=false;outputs(0,0);}
void handleLine(char *line){
 if(strncmp(line,"PUMP,",5)==0){
  if(strcmp(line,"PUMP,1")==0){pumpAt=millis();setPump(true);}
  else if(strcmp(line,"PUMP,0")==0)setPump(false);
  else stopRover();
  return;
 }
 bool test=strncmp(line,"MTEST,",6)==0;
 bool cameraClear=strncmp(line,"CNO,",4)==0;
 if(!test&&!cameraClear&&strncmp(line,"CMD,",4)!=0){stopRover();return;}
 char *payload=line+(test?6:4);
 char *end;double t=strtod(payload,&end);
 if(end==payload||*end!=','){stopRover();return;}
 char *start=end+1;double s=strtod(start,&end);
 if(end==start||*end||!isfinite(t)||!isfinite(s)||fabs(t)>1||fabs(s)>30){stopRover();return;}
 uint32_t now=millis();commandAt=now;
 bool fresh=sonarAt&&uint32_t(now-sonarAt)<=300;
 if(t>0&&!test&&(!fresh||!(sonarValid ? distanceCm>=40 : cameraClear))){stopRover();return;}
 manualSonarBypass=test;
 allowNoEcho=cameraClear;
 if(cameraClear&&t>.12)t=.12;
 if(test)t=constrain(t,-.2,.2);
 outputs(t,s);
}
bool sonarWaitingForLow=false;
uint32_t sonarWaitAt=0;

void reportSonar(double distance, bool noEcho) {
 distanceCm=distance;
 sonarValid=distance>=2&&distance<=400;

 sonarAt=millis();
 piSerial.print("SONAR,");
 if(sonarValid)piSerial.println(distanceCm,1);
 else piSerial.println(noEcho?"NO_ECHO":"NO_RANGE");
 if(throttle>0&&!manualSonarBypass&&!(sonarValid ? distanceCm>=40 : allowNoEcho))stopRover();
}

void readSonar(uint32_t now) {
 if(sonarWaitingForLow){
  const bool returnedLow=digitalRead(ECHO)==LOW;
  if(!returnedLow&&uint32_t(now-sonarWaitAt)<35)return;
  sonarWaitingForLow=false;
  reportSonar(0,returnedLow);
  return;
 }
 if(uint32_t(now-sonarAt)<100)return;
 if(digitalRead(ECHO)==HIGH){
  reportSonar(0,false);
  return;
 }
 digitalWrite(TRIG,LOW);delayMicroseconds(2);digitalWrite(TRIG,HIGH);delayMicroseconds(10);digitalWrite(TRIG,LOW);
 const unsigned long duration=pulseIn(ECHO,HIGH,25000);
 if(duration==0&&digitalRead(ECHO)==HIGH){
  // Let the main loop keep polling the gyro while waiting for the pulse to end.
  sonarWaitingForLow=true;
  sonarWaitAt=millis();
  return;
 }
 const double distance=duration*.0343/2;
 reportSonar(distance,duration==0||distance>400);
}
void findBMI270() {
    accelProbeAt = millis();
    accelAvailable = false;
    accelAt = 0;
    for (uint8_t address : {uint8_t(0x68), uint8_t(0x69)}) {
        Wire.beginTransmission(address);
        Wire.write(0x00);
        if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, uint8_t(1)) != 1
            || Wire.read() != 0x24) continue;
        if (imu.beginI2C(address) != BMI2_OK) continue;
        accelReadFailures = 0;
        accelAvailable = true;
        piSerial.println("WARN,BMI270 detected");
        break;
    }
}

void expireYaw(uint32_t now) {
    if (yawReady && uint32_t(now - yawSampleAt) > YAW_MAX_GAP_MS) {
        yawReady = false;
        yawInvalidated = true;
        expiredYawTiming = yawTiming;
        expiredYawTiming.gapUs = micros() - yawSampleUs;
        yawTimingPending = true;
    }
}

void updateYaw(uint32_t sampleAt, float rawRate) {
    if (!YAW_CALIBRATED) return;
    expireYaw(sampleAt);
    if (yawInvalidated) return;

    const uint32_t interval = sampleAt - yawSampleAt;
    const float rate = YAW_SIGN * YAW_SCALE * (rawRate - YAW_BIAS_DPS);
    if (yawSampled && interval <= YAW_MAX_GAP_MS) {
        yawReady = true;
        yawDeg = fmodf(yawDeg + (previousYawRate + rate) * 0.5f * (interval / 1000.0f), 360.0f);
        if (yawDeg < 0) yawDeg += 360.0f;
        if (yawDeg >= 360.0f) yawDeg = 0.0f;
    }
    yawSampled = true;
    yawSampleAt = sampleAt;
    previousYawRate = rate;
    yawSampleUs = micros();
    yawTiming = {};
}

void readBMI270(uint32_t now) {
    expireYaw(now);
    if (!accelAvailable) {
        if (uint32_t(now - accelProbeAt) >= 1000 && throttle == 0) findBMI270();
        return;
    }
    if (uint32_t(now - accelPoll) < 20) return;
    accelPoll = now;
    const uint32_t readStart = micros();
    const int8_t readResult = imu.getSensorData();
    const uint32_t readUs = micros() - readStart;
    if (readUs > yawTiming.gyroReadUs) yawTiming.gyroReadUs = readUs;
    if (readResult != BMI2_OK) {
        ++yawTiming.gyroErrors;
        accelAt = 0;
        expireYaw(millis());
        if (++accelReadFailures >= 5) {
            accelAvailable = false;
            accelProbeAt = now;
        }
        return;
    }
    accelReadFailures = 0;
    accelAt = millis();
    accelMps2[0] = imu.data.accelX * 9.80665f;
    accelMps2[1] = imu.data.accelY * 9.80665f;
    accelMps2[2] = imu.data.accelZ * 9.80665f;
    gyroDps[0] = imu.data.gyroX;
    gyroDps[1] = imu.data.gyroY;
    gyroDps[2] = imu.data.gyroZ;
    updateYaw(accelAt, gyroDps[YAW_AXIS]);
}
void setup(){
 digitalWrite(PUMP,LOW);pinMode(PUMP,OUTPUT);setPump(false);
 Serial.begin(115200);
 WiFi.mode(WIFI_OFF);

 piSerial.setRxBufferSize(2048);
 piSerial.begin(115200,SERIAL_8N1,PI_RX,PI_TX);
 if(!ledcAttach(ESC,50,PWM_BITS)||!ledcAttach(SERVO,50,PWM_BITS)){
  pinMode(ESC,INPUT);pinMode(SERVO,INPUT);while(true)delay(1000);
 }
 stopRover();pinMode(TRIG,OUTPUT);digitalWrite(TRIG,LOW);pinMode(ECHO,INPUT); // External echo divider supplies the pull-down, including input-only GPIO34.
 Wire.begin(IMU_SDA, IMU_SCL, 100000);
 Wire.setTimeOut(20);
 findBMI270();
 esp_task_wdt_config_t config={};config.timeout_ms=2000;config.trigger_panic=true;
 esp_err_t r=esp_task_wdt_init(&config);if(r==ESP_ERR_INVALID_STATE)r=esp_task_wdt_reconfigure(&config);
 if(r!=ESP_OK||esp_task_wdt_add(nullptr)!=ESP_OK){stopRover();while(true)delay(1000);}
 piSerial.println("READY,PAWS_CSV_2");
 piSerial.println("YAW_DIAG,2");
}
void loop(){
 uint32_t now=millis();if(pumpOn&&uint32_t(now-pumpAt)>500)setPump(false);if(uint32_t(now-commandAt)>500)stopRover();
 static char uartLine[96];static unsigned uartLength=0;static bool uartDiscard=false;
 for(int i=0;i<256&&piSerial.available();++i){
  char c=piSerial.read();
  if(c=='\n'){
   if(!uartDiscard){uartLine[uartLength]=0;handleLine(uartLine);}
   uartLength=0;uartDiscard=false;
  }else if(c!='\r'&&!uartDiscard){
   if(uartLength<sizeof(uartLine)-1)uartLine[uartLength++]=c;
   else{uartDiscard=true;uartLength=0;stopRover();}
  }
 }
 readSonar(millis());now=millis();readBMI270(now);
 if(uint32_t(now-sensorAt)>=200){
  sensorAt=now;
  const bool fresh = accelAvailable && accelAt && uint32_t(millis() - accelAt) < 200;
  if (fresh) {
   piSerial.print("ACC,270");
   for (float axis : accelMps2) { piSerial.print(','); piSerial.print(axis, 4); }
   piSerial.println();
   piSerial.print("IMU");
   for (float axis : accelMps2) { piSerial.print(','); piSerial.print(axis, 4); }
   for (float axis : gyroDps) { piSerial.print(','); piSerial.print(axis, 4); }
   piSerial.println();
  } else {
   piSerial.println("ACC,INVALID");
   piSerial.println("IMU,INVALID");
  }
  expireYaw(millis());
  if (yawReady) {
   piSerial.print("ATT,"); piSerial.print(yawDeg >= 359.9995f ? 0.f : yawDeg, 3);
   piSerial.println(",1");
  } else piSerial.println("ATT,0.000,0");
  if (yawTimingPending) {
   piSerial.print("YAW_TIMING,"); piSerial.print(expiredYawTiming.gapUs);
   piSerial.print(','); piSerial.print(expiredYawTiming.escUs);
   piSerial.print(','); piSerial.print(expiredYawTiming.steeringUs);
   piSerial.print(','); piSerial.print(expiredYawTiming.gyroReadUs);
   piSerial.print(','); piSerial.print(expiredYawTiming.pwmWrites);
   piSerial.print(','); piSerial.println(expiredYawTiming.gyroErrors);
   yawTimingPending = false;
  }
  piSerial.print("PUMP,");piSerial.println(pumpOn?1:0);
  piSerial.print("MOTOR,");piSerial.print(throttle,3);piSerial.print(',');piSerial.println(steering,2);
 }
 if(throttle>0&&!manualSonarBypass&&uint32_t(millis()-sonarAt)>300)stopRover();
 if(uint32_t(millis()-commandAt)>500)stopRover();esp_task_wdt_reset();delay(2);
}

