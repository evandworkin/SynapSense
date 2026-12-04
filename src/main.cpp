#include <Arduino.h>
#include <LSM6DS3.h>
#include <Wire.h>
#include <bluefruit.h>
#include "Detector.h"

LSM6DS3 imu(I2C_MODE,0x6A);
BLEUart bleuart;
MotionDetector detector;
constexpr uint32_t SampleUs=62500;
uint32_t nextSample=0,sequence=0,droppedLines=0,lastFault=0;
bool imuOK=false,eventLatched=false;
int beginStatus=-1,ctrlReadStatus=-1,ctrlWriteStatus=-1;
unsigned negativeChecks=0;
char output[4096]; unsigned outHead=0,outTail=0;
void queueLine(const char* line) {
    if(!Serial)return;
    unsigned length=strlen(line),space=(outTail+sizeof(output)-outHead-1)%sizeof(output);
    if(length+1>space){++droppedLines;return;}
    for(unsigned i=0;i<length;++i){output[outHead]=line[i];outHead=(outHead+1)%sizeof(output);}
    output[outHead]='\n';outHead=(outHead+1)%sizeof(output);
}
void flushUSB() {
    if(!Serial){outHead=outTail=0;return;}
    int space=Serial.availableForWrite();
    while(space-->0&&outTail!=outHead){Serial.write(uint8_t(output[outTail]));outTail=(outTail+1)%sizeof(output);}
}
bool readMotion(uint8_t* bytes) {
    // Driver readRegisterRegion does not report short I2C reads; check length here.
    Wire1.beginTransmission(0x6A);Wire1.write(LSM6DS3_ACC_GYRO_OUTX_L_G);
    if(Wire1.endTransmission(false)!=0)return false;
    if(Wire1.requestFrom(uint8_t(0x6A),uint8_t(12))!=12)return false;
    for(unsigned i=0;i<12;++i){if(!Wire1.available())return false;bytes[i]=Wire1.read();}
    return true;
}
void diagnoseIMU() {
    char line[160];
    snprintf(line,sizeof(line),"# IMU begin=%d ctrl_read=%d ctrl_write=%d",beginStatus,ctrlReadStatus,ctrlWriteStatus);queueLine(line);
    for(uint8_t address=0x6A;address<=0x6B;++address) {
        Wire1.beginTransmission(address);Wire1.write(0x0F);
        int status=Wire1.endTransmission(false);int id=-1;
        if(status==0&&Wire1.requestFrom(address,uint8_t(1))==1)id=Wire1.read();
        snprintf(line,sizeof(line),"# IMU internal bus address=0x%02X I2C_status=%d WHO_AM_I=%d",address,status,id);queueLine(line);
    }
}
void resetEvent() {detector.reset();eventLatched=false;negativeChecks=0;}
void setup() {
    pinMode(LED_RED,OUTPUT);pinMode(LED_GREEN,OUTPUT);pinMode(LED_BLUE,OUTPUT);
    digitalWrite(LED_RED,HIGH);digitalWrite(LED_GREEN,HIGH);digitalWrite(LED_BLUE,HIGH);
    Serial.begin(115200);
    imu.settings.accelRange=4;imu.settings.accelSampleRate=104;
    imu.settings.gyroRange=2000;imu.settings.gyroSampleRate=104;
    beginStatus=int(imu.begin());imuOK=beginStatus==IMU_SUCCESS;
    uint8_t ctrl=0;
    if(imuOK){ctrlReadStatus=int(imu.readRegister(&ctrl,LSM6DS3_ACC_GYRO_CTRL3_C));imuOK=ctrlReadStatus==IMU_SUCCESS;}
    if(imuOK){ctrlWriteStatus=int(imu.writeRegister(LSM6DS3_ACC_GYRO_CTRL3_C,ctrl|0x44));imuOK=ctrlWriteStatus==IMU_SUCCESS;}
    Bluefruit.begin();Bluefruit.setTxPower(4);Bluefruit.setName("SynapSense-Test");bleuart.begin();
    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.addTxPower();Bluefruit.Advertising.addService(bleuart);
    Bluefruit.ScanResponse.addName();Bluefruit.Advertising.restartOnDisconnect(true);
    Bluefruit.Advertising.setInterval(32,244);Bluefruit.Advertising.setFastTimeout(30);Bluefruit.Advertising.start(0);
    nextSample=micros()+SampleUs;
}
void loop() {
    flushUSB();
    static bool wasConnected=false;
    bool connected=bool(Serial);
    if(connected&&!wasConnected){
        diagnoseIMU();
        queueLine("# SynapSense simulated-motion prototype v1; acceleration=g; gyro=deg/s; detector=16Hz/64/16/3");
        queueLine("# D,seq,t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,valid,ready,checked,positive,streak,active,event,dominant_hz,high_band,axis_dominance,autocorrelation,dropped_lines");
    }
    wasConnected=connected;
    while(Serial.available()){int command=Serial.read();if(command=='R'){resetEvent();sequence=0;queueLine("# RESET");}else if(command=='I')diagnoseIMU();}
    if(!imuOK){
        digitalWrite(LED_RED,(millis()/500)%2 ? LOW:HIGH);
        if(millis()-lastFault>=1000){queueLine("# ERROR IMU initialization failed; detection stopped; check Sense board");lastFault=millis();}
        return;
    }
    digitalWrite(LED_RED,eventLatched&&((millis()/200)%2) ? LOW:HIGH);
    uint32_t now=micros();
    if(int32_t(now-nextSample)<0)return;
    if(now-nextSample>5000){resetEvent();queueLine("# ERROR sampling late >5ms; buffer reset");nextSample=now;}
    nextSample+=SampleUs;
    uint8_t bytes[12]={};
    bool valid=readMotion(bytes);
    int16_t raw[6];
    for(unsigned i=0;i<6;++i)raw[i]=int16_t(uint16_t(bytes[2*i])|(uint16_t(bytes[2*i+1])<<8));
    float gx=raw[0]*0.07f,gy=raw[1]*0.07f,gz=raw[2]*0.07f;
    float ax=raw[3]*0.000122f,ay=raw[4]*0.000122f,az=raw[5]*0.000122f;
    bool clipped=abs(int(raw[3]))>32000||abs(int(raw[4]))>32000||abs(int(raw[5]))>32000;
    valid=valid&&!clipped;
    bool checked=false,newEvent=false;
    if(valid)checked=detector.add(ax,ay,az);
    else {resetEvent();queueLine(clipped?"# ERROR acceleration clipped; buffer reset":"# ERROR I2C read failed; buffer reset");}
    if(checked){
        if(detector.active&&!eventLatched){eventLatched=true;newEvent=true;}
        negativeChecks=detector.windowPositive ? 0:negativeChecks+1;
        if(negativeChecks>=3)eventLatched=false;
    }
    if(newEvent){
        queueLine("# EVENT suspected simulated-seizure-like movement");
        if(Bluefruit.connected()&&bleuart.notifyEnabled())bleuart.print("SUSPECTED_MOTION\n");
    }
    char line[384];
    snprintf(line,sizeof(line),"D,%lu,%lu,%.7f,%.7f,%.7f,%.5f,%.5f,%.5f,%u,%u,%u,%u,%u,%u,%u,%.5f,%.7f,%.7f,%.7f,%lu",
        (unsigned long)sequence++,(unsigned long)now,ax,ay,az,gx,gy,gz,
        unsigned(valid),unsigned(detector.ready),unsigned(checked),unsigned(detector.windowPositive),detector.streak,unsigned(detector.active),unsigned(newEvent),
        detector.features.dominantHz,detector.features.highBand,detector.features.axisDominance,detector.features.autocorrelation,(unsigned long)droppedLines);
    queueLine(line);
}
