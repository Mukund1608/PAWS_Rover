// ESP32 Dev Module (30-pin classic) or ESP32-S3 / Arduino-ESP32 3.x. GPS and KX13x accelerometer optional.
// Library: TinyGPSPlus 1.0.3. KX132/KX134 register driver follows vendor register map.
#include <Arduino.h>
#include <TinyGPSPlus.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <lwip/sockets.h>
#include "wifi_config.h"
// Select by chip target; never use ESP32-S3 wiring on a classic ESP32.
#if CONFIG_IDF_TARGET_ESP32
constexpr int ESC=25,SERVO=26,TRIG=27,ECHO=34;
constexpr int GPS_RX=32,GPS_TX=33,IMU_SDA=21,IMU_SCL=22;
constexpr int PI_RX=3,PI_TX=1;
HardwareSerial &piSerial=Serial0; // Shared ROM programming and rover UART0.
#else
constexpr int ESC=15,SERVO=16,TRIG=5,ECHO=4;
constexpr int GPS_RX=17,GPS_TX=18,IMU_SDA=7,IMU_SCL=6;
constexpr int PI_RX=44,PI_TX=43;
HardwareSerial &piSerial=Serial0;
#endif
constexpr int PUMP=15;
static_assert(PUMP!=ESC&&PUMP!=SERVO,"Pump conflicts with motor PWM pins");
bool pumpOn=false;uint32_t pumpAt=0;
void setPump(bool on){pumpOn=on;digitalWrite(PUMP,on?HIGH:LOW);}
constexpr int PWM_BITS=14;
constexpr uint32_t PWM_PERIOD_COUNTS=1UL<<PWM_BITS;
HardwareSerial gpsSerial(2);TinyGPSPlus gps;
bool accelAvailable=false,sonarValid=false,discard=false,manualSonarBypass=false;
uint32_t sonarAt=0,sensorAt=0,commandAt=0;
double distanceCm=0;float throttle=0,steering=0;
uint8_t accelAddress=0,accelModel=0,accelReadFailures=0;
uint32_t accelAt=0,accelPoll=0,accelProbeAt=0;
float accelMps2[3]={0,0,0};
char line[96];unsigned lineLength=0;
WiFiServer wifiServer(3333);
WiFiClient wifiClient;
bool wifiAuthenticated=false,wifiStarted=false;
uint32_t wifiAcceptedAt=0;
void stopRover();
class Telemetry : public Print {
 char packet[256];size_t used=0;
 public:
 size_t write(uint8_t b) override {return write(&b,1);}
 size_t write(const uint8_t *buf,size_t n) override {
  piSerial.write(buf,n);
  for(size_t i=0;i<n;++i){
   if(used<sizeof(packet))packet[used++]=buf[i];
   if(buf[i]=='\n'){
    if(wifiAuthenticated&&wifiClient.connected()){
     // Never block motor timeout handling on TCP backpressure.
     int sent=::send(wifiClient.fd(),packet,used,MSG_DONTWAIT);
     if(sent!=int(used)){wifiClient.stop();wifiAuthenticated=false;stopRover();}
    }
    used=0;
   }
  }
  return n;
 }
} telemetry;
void outputs(float t,float s){
 throttle=constrain(t,-.2f,.2f);steering=constrain(s,-30.f,30.f);
 int escUs=1500+lround(throttle*500),servoUs=1500-lround(steering/30*250);
 ledcWrite(ESC,lround(escUs*PWM_PERIOD_COUNTS/20000.0));ledcWrite(SERVO,lround(servoUs*PWM_PERIOD_COUNTS/20000.0));
}
void stopRover(){setPump(false);manualSonarBypass=false;outputs(0,0);}
void handleLine(char *line){
 if(strncmp(line,"PUMP,",5)==0){
  if(strcmp(line,"PUMP,1")==0){pumpAt=millis();setPump(true);}
  else if(strcmp(line,"PUMP,0")==0)setPump(false);
  else stopRover();
  return;
 }
 bool test=strncmp(line,"MTEST,",6)==0;
 if(!test&&strncmp(line,"CMD,",4)!=0){stopRover();return;}
 char *payload=line+(test?6:4);
 char *end;double t=strtod(payload,&end);
 if(end==payload||*end!=','){stopRover();return;}
 char *start=end+1;double s=strtod(start,&end);
 if(end==start||*end||!isfinite(t)||!isfinite(s)||fabs(t)>1||fabs(s)>30){stopRover();return;}
 uint32_t now=millis();commandAt=now;
 bool fresh=sonarValid&&uint32_t(now-sonarAt)<=300;
 if(t>0&&!test&&(!fresh||distanceCm<40)){stopRover();return;}
 manualSonarBypass=test;
 if(test)t=constrain(t,-.2,.2);
 outputs(t,s);
}
void serviceWiFi(){
 if(WiFi.status()!=WL_CONNECTED){
  if(wifiStarted){stopRover();wifiClient.stop();wifiAuthenticated=false;wifiStarted=false;MDNS.end();}
  return;
 }
 if(!wifiStarted){
  MDNS.begin("paws-esp32");MDNS.addService("paws","tcp",3333);
  wifiServer.begin();wifiStarted=true;
  Serial.print("WiFi IP: ");Serial.println(WiFi.localIP());
 }
 if(wifiClient&&!wifiClient.connected()){
  stopRover();wifiClient.stop();wifiAuthenticated=false;lineLength=0;discard=false;
 }
 if(!wifiClient){
  wifiClient=wifiServer.accept();
  if(wifiClient){stopRover();wifiClient.setNoDelay(true);wifiClient.setTimeout(100);wifiAcceptedAt=millis();wifiAuthenticated=false;lineLength=0;discard=false;}
 }
 if(wifiClient&&!wifiAuthenticated&&uint32_t(millis()-wifiAcceptedAt)>2000){wifiClient.stop();stopRover();}
 for(int i=0;i<256&&wifiClient.available();++i){
  char c=wifiClient.read();
  if(c=='\n'){
   if(!discard){
    line[lineLength]=0;
    if(!wifiAuthenticated){
     if(strcmp(line,"AUTH," PAWS_WIFI_TOKEN)==0){wifiAuthenticated=true;wifiClient.println("READY,PAWS_WIFI_1");}
     else {wifiClient.stop();stopRover();}
    }else handleLine(line);
   }
   lineLength=0;discard=false;
  }else if(c!='\r'&&!discard){
   if(lineLength<sizeof(line)-1)line[lineLength++]=c;
   else{discard=true;lineLength=0;stopRover();wifiClient.stop();wifiAuthenticated=false;}
  }
 }
}
void readSonar(uint32_t now){
 if(uint32_t(now-sonarAt)<100)return;
 digitalWrite(TRIG,LOW);delayMicroseconds(2);digitalWrite(TRIG,HIGH);delayMicroseconds(10);digitalWrite(TRIG,LOW);
 unsigned long duration=pulseIn(ECHO,HIGH,25000); // bounded wait, no echo is invalid
 distanceCm=duration*.0343/2;sonarValid=duration>0&&distanceCm>=2&&distanceCm<=400;sonarAt=millis();
 telemetry.print("SONAR,");if(sonarValid)telemetry.println(distanceCm,1);else telemetry.println("INVALID");
 if(throttle>0&&!manualSonarBypass&&(!sonarValid||distanceCm<40))stopRover();
}
// Kionix KX134 TRM: WHO_AM_I=0x13, CNTL1=0x1B, ODCNTL=0x21,
// coherent little-endian XYZ output at 0x08. SparkFun KX132 uses the same map.
bool accelRead(uint8_t address,uint8_t reg,uint8_t *data,uint8_t count){
 Wire.beginTransmission(address);Wire.write(reg);
 if(Wire.endTransmission(false)!=0||Wire.requestFrom(address,count)!=count)return false;
 for(uint8_t i=0;i<count;++i)data[i]=Wire.read();
 return true;
}
bool accelWrite(uint8_t address,uint8_t reg,uint8_t value){
 Wire.beginTransmission(address);Wire.write(reg);Wire.write(value);
 return Wire.endTransmission()==0;
}
void findAccelerometer(){
 static bool wireStarted=false;
 accelProbeAt=millis();accelAvailable=false;accelAt=0;
 for(int swapped=0;swapped<2&&!accelAvailable;++swapped){
  if(wireStarted)Wire.end();
  int sda=swapped?IMU_SCL:IMU_SDA,scl=swapped?IMU_SDA:IMU_SCL;
  wireStarted=Wire.begin(sda,scl);if(!wireStarted)continue;
  Wire.setClock(100000);Wire.setTimeOut(20);
  for(uint8_t address:{uint8_t(0x1E),uint8_t(0x1F)}){
   uint8_t id=0,control=0;
   if(!accelRead(address,0x13,&id,1)||(id!=0x46&&id!=0x3D))continue;
   // Standby before changing ODR/range, then high-resolution operation.
   // GSEL=0: KX134 +/-8g; KX132 +/-2g. ODR 0x06 = 50Hz.
   if(!accelWrite(address,0x1B,0)||!accelWrite(address,0x21,0x06)||
      !accelWrite(address,0x1B,0xC0)||!accelRead(address,0x1B,&control,1)||control!=0xC0)continue;
   accelAddress=address;accelModel=id==0x46?134:132;accelReadFailures=0;accelAvailable=true;
   telemetry.print("WARN,KX");telemetry.print(accelModel);telemetry.print(" detected SDA=");
   telemetry.print(sda);telemetry.print(" SCL=");telemetry.println(scl);
   break;
  }
 }
}
void readAccelerometer(uint32_t now){
 if(!accelAvailable){if(uint32_t(now-accelProbeAt)>1000)findAccelerometer();return;}
 if(uint32_t(now-accelPoll)<20)return;accelPoll=now;
 uint8_t raw[6];
 if(!accelRead(accelAddress,0x08,raw,6)){
  // Retry isolated I2C errors at the normal poll rate; retain only fresh data.
  if(++accelReadFailures>=5){accelAvailable=false;accelAt=0;accelProbeAt=now;}
  return;
 }
 accelReadFailures=0;
 float scale=(accelModel==134?8.f:2.f)*9.80665f/32768.f;
 for(int axis=0;axis<3;++axis){
  int16_t counts=int16_t(uint16_t(raw[2*axis])|(uint16_t(raw[2*axis+1])<<8));
  accelMps2[axis]=counts*scale;
 }
 accelAt=millis();
}
void setup(){
 digitalWrite(PUMP,LOW);pinMode(PUMP,OUTPUT);setPump(false);
 Serial.begin(115200);
 WiFi.mode(WIFI_STA);WiFi.setHostname("paws-esp32");WiFi.setAutoReconnect(true);WiFi.setSleep(false);
 WiFi.begin(PAWS_WIFI_SSID,PAWS_WIFI_PASSWORD);
 piSerial.setRxBufferSize(2048);
 piSerial.begin(115200,SERIAL_8N1,PI_RX,PI_TX);
 if(!ledcAttach(ESC,50,PWM_BITS)||!ledcAttach(SERVO,50,PWM_BITS)){
  pinMode(ESC,INPUT);pinMode(SERVO,INPUT);while(true)delay(1000);
 }
 stopRover();pinMode(TRIG,OUTPUT);digitalWrite(TRIG,LOW);pinMode(ECHO,INPUT); // External echo divider supplies the pull-down, including input-only GPIO34.
 gpsSerial.setRxBufferSize(2048);gpsSerial.begin(9600,SERIAL_8N1,GPS_RX,GPS_TX);
 findAccelerometer();
 esp_task_wdt_config_t config={};config.timeout_ms=2000;config.trigger_panic=true;
 esp_err_t r=esp_task_wdt_init(&config);if(r==ESP_ERR_INVALID_STATE)r=esp_task_wdt_reconfigure(&config);
 if(r!=ESP_OK||esp_task_wdt_add(nullptr)!=ESP_OK){stopRover();while(true)delay(1000);}
 telemetry.println("READY,PAWS_CSV_2");
}
void loop(){
 uint32_t now=millis();if(pumpOn&&uint32_t(now-pumpAt)>500)setPump(false);if(uint32_t(now-commandAt)>500)stopRover();
 for(int i=0;i<512&&gpsSerial.available();++i)gps.encode(gpsSerial.read());
 serviceWiFi();
 // Independent framing prevents partial UART and Wi-Fi commands mixing.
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
 readSonar(millis());now=millis();readAccelerometer(now);
 if(uint32_t(now-sensorAt)>=200){
  sensorAt=now;
  if(gps.location.isValid()&&gps.location.age()<1500){
   telemetry.print("GPS,");telemetry.print(gps.location.lat(),6);telemetry.print(',');telemetry.println(gps.location.lng(),6);
  }else telemetry.println("GPS,INVALID");
  if(accelAvailable&&accelAt&&uint32_t(now-accelAt)<200){
   telemetry.print("ACC,");telemetry.print(accelModel);
   for(int axis=0;axis<3;++axis){telemetry.print(',');telemetry.print(accelMps2[axis],4);}
   telemetry.println();
  }else telemetry.println("ACC,INVALID");
  // Accelerometer-only device: never fabricate gyro readings or yaw readiness.
  telemetry.println("IMU,INVALID");telemetry.println("ATT,0.000,0");
  telemetry.print("PUMP,");telemetry.println(pumpOn?1:0);
  telemetry.print("MOTOR,");telemetry.print(throttle,3);telemetry.print(',');telemetry.println(steering,2);
 }
 if(uint32_t(millis()-commandAt)>500)stopRover();esp_task_wdt_reset();delay(2);
}

