/*
  ESP32 + IMU WHO_AM_I 0x74: accelerometer/gyro orientation diagnostic.
  Not WFLC and not a depth measurement. Do NOT double-integrate this output.
  Accel +/-2g, gyro +/-250deg/s. Read both in one 14-byte transaction.
  Prior approximate Z calibration retained; X/Y calibration is incomplete.
*/
#include <Wire.h>
#include "Orientation6D.h"

constexpr uint8_t ADDR=0x68;
constexpr uint32_t PERIOD_US=10000;
constexpr float G=9.80665f, DEG_TO_RAD_F=.01745329252f;
constexpr float Z_OFFSET=-.100824f, Z_SCALE=1.014038f;

Orientation6D orientation;
float biasX=0,biasY=0,biasZ=0;
bool running=false;
uint32_t due=0,previous=0,startTime=0;
int count=0;
const char *readError="";

bool writeReg(uint8_t reg,uint8_t value) {
  Wire.beginTransmission(ADDR);Wire.write(reg);Wire.write(value);
  return Wire.endTransmission()==0;
}
bool readReg(uint8_t reg,uint8_t *b,uint8_t n) {
  Wire.beginTransmission(ADDR);Wire.write(reg);
  if(Wire.endTransmission(false)!=0) return false;
  if(Wire.requestFrom(ADDR,n,true)!=n) return false;
  for(int i=0;i<n;++i)b[i]=Wire.read();
  return true;
}
int16_t signedWord(uint8_t hi,uint8_t lo){return (int16_t)(((uint16_t)hi<<8)|lo);}
bool readSample(Sample &s) {
  uint8_t b[14];s.time=micros();
  if(!readReg(0x3B,b,14)){readError="# I2C OKUMA HATASI";return false;}
  int16_t a[3],g[3];
  for(int i=0;i<3;++i){
    a[i]=signedWord(b[2*i],b[2*i+1]);
    g[i]=signedWord(b[8+2*i],b[9+2*i]);
    if(a[i]>32000 || a[i]<-32000){readError="# IVME OLCUM SINIRI";return false;}
    if(g[i]>32000 || g[i]<-32000){readError="# JIROSKOP OLCUM SINIRI";return false;}
  }
  s.ax=a[0]/16384.0f*G;s.ay=a[1]/16384.0f*G;
  s.az=(a[2]/16384.0f-Z_OFFSET)/Z_SCALE*G;
  s.gx=g[0]/131.0f;s.gy=g[1]/131.0f;s.gz=g[2]/131.0f;
  return true;
}
void stopError(const char *why){running=false;Serial.println(why);Serial.println("# Tekrar denemek icin 1 gonder.");}
bool waitSample(uint32_t &next,Sample &s) {
  while((int32_t)(micros()-next)<0)delayMicroseconds(50);
  if((uint32_t)(micros()-next)>3000){readError="# ZAMANLAMA GECIKMESI";return false;}
  next+=PERIOD_US;return readSample(s);
}
void beginTest() {
  running=false;
  Serial.println("# 3 saniye hazirlik. Sensoru sert, hareketsiz bir yere birak.");Serial.flush();delay(3000);
  Serial.println("# KALIBRASYON: 3 saniye dokunma. Jiroskop ofseti olculuyor.");Serial.flush();
  float mean[6]={},m2[6]={};uint32_t next=micros()+PERIOD_US;
  for(int n=1;n<=300;++n){
    Sample s;if(!waitSample(next,s)){stopError(readError);return;}
    float v[6]={s.ax,s.ay,s.az,s.gx,s.gy,s.gz};
    for(int j=0;j<6;++j){float d=v[j]-mean[j];mean[j]+=d/n;m2[j]+=d*(v[j]-mean[j]);}
  }
  for(int j=0;j<6;++j){
    float sd=sqrtf(m2[j]/299);
    if(sd>(j<3?.015f*G:.5f)){stopError("# Kalibrasyonda hareket/titresim var.");return;}
  }
  float norm=sqrtf(mean[0]*mean[0]+mean[1]*mean[1]+mean[2]*mean[2]);
  if(norm<.8f*G || norm>1.2f*G){stopError("# Sabit ivme buyuklugu beklenen aralikta degil.");return;}
  biasX=mean[3];biasY=mean[4];biasZ=mean[5];
  if(fabsf(biasX)>10 || fabsf(biasY)>10 || fabsf(biasZ)>10){stopError("# Jiroskop sabit ofseti buyuk. Donmeden yeniden dene.");return;}
  orientation.init(mean[0],mean[1],mean[2]);
  Serial.print("# gyro_bias_dps: ");Serial.print(biasX,5);Serial.print(",");Serial.print(biasY,5);Serial.print(",");Serial.println(biasZ,5);
  Serial.print("# sabit_ivme_g: ");Serial.println(norm/G,5);
  Serial.println("# BASLADI: ilk 5 saniye SABIT TUT.");
  Serial.println("t_us,evre,ax_g,ay_g,az_cal_g,gx_dps,gy_dps,gz_dps,roll_deg,pitch_deg,lin_x_ms2,lin_y_ms2,lin_z_ms2");
  Serial.flush();count=0;due=micros()+PERIOD_US;startTime=due;previous=due-PERIOD_US;running=true;
}
void setup(){
  Serial.begin(115200);delay(1000);Wire.begin(21,22);Wire.setClock(100000);Wire.setTimeOut(50);
  uint8_t id;bool ok=readReg(0x75,&id,1)&&id==0x74;
  if(!ok){Serial.println("# Beklenen 0x74 kimligi okunamadi.");while(true)delay(1000);}
  ok=writeReg(0x6B,0x80);delay(200);ok=ok&&writeReg(0x6B,0x01);delay(100);
  ok=ok&&writeReg(0x6C,0x00)&&writeReg(0x1C,0x00)&&writeReg(0x1B,0x00)&&
     writeReg(0x1D,0x04)&&writeReg(0x1A,0x04)&&writeReg(0x19,0x09);
  uint8_t aconf,gconf;
  ok=ok&&readReg(0x1C,&aconf,1)&&readReg(0x1B,&gconf,1)&&((aconf&0x18)==0)&&((gconf&0x1B)==0);
  if(!ok){Serial.println("# Sensor ayarlari dogrulanamadi.");while(true)delay(1000);}
  delay(200);
  Serial.println("# YONELIM_TEST_V1 HAZIR. Baslat: 1. Durdur: 0. Seri hiz:115200.");
  Serial.println("# Bu test mesafe hesaplamaz. Kalibrasyon sirasinda sabit tut.");
}
void loop(){
  if(Serial.available()){
    char c=Serial.read();
    if(c=='0'){running=false;Serial.println("# DURDU");}
    if(c=='1'&&!running)beginTest();
  }
  if(!running || (int32_t)(micros()-due)<0)return;
  if((uint32_t)(micros()-due)>3000){stopError("# ZAMANLAMA GECIKMESI");return;}
  due+=PERIOD_US;Sample s;
  if(!readSample(s)){stopError(readError);return;}
  float dt=(uint32_t)(s.time-previous)*1e-6f;previous=s.time;
  if(dt<.005f || dt>.015f){stopError("# Ornek araligi uygun degil.");return;}
  float gx=s.gx-biasX,gy=s.gy-biasY,gz=s.gz-biasZ;
  orientation.update(s.ax,s.ay,s.az,gx*DEG_TO_RAD_F,gy*DEG_TO_RAD_F,gz*DEG_TO_RAD_F,dt);
  ++count;
  if(count%5==0){
    float lx,ly,lz;orientation.linearWorld(s.ax,s.ay,s.az,lx,ly,lz);
    Serial.print(s.time-startTime);Serial.print(",");
    Serial.print(count<=500?"SABIT":(count<=1500?"EGIM":"SABIT_SON"));
    Serial.print(",");Serial.print(s.ax/G,4);Serial.print(",");Serial.print(s.ay/G,4);Serial.print(",");Serial.print(s.az/G,4);
    Serial.print(",");Serial.print(gx,3);Serial.print(",");Serial.print(gy,3);Serial.print(",");Serial.print(gz,3);
    Serial.print(",");Serial.print(orientation.rollDeg(),2);Serial.print(",");Serial.print(orientation.pitchDeg(),2);
    Serial.print(",");Serial.print(lx,4);Serial.print(",");Serial.print(ly,4);Serial.print(",");Serial.println(lz,4);
  }
  if(count==500)Serial.println("# SIMDI EG: 10 saniye yavasca saga-sola ve one-arkaya. Bas-birak yapma.");
  if(count==1500)Serial.println("# BASLANGIC KONUMUNA DON VE SABIT TUT: son 10 saniye.");
  if(count>=2500){running=false;Serial.println("# BITTI. Kaydin tamamini gonder.");}
}

