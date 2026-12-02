/*
  ESP32 + IMU WHO_AM_I 0x74: accelerometer/gyro orientation diagnostic.
  Not WFLC and not a depth measurement. Do NOT double-integrate this output.
  Accel +/-2g, gyro +/-250deg/s. Read both in one 14-byte transaction.
  Prior approximate Z calibration retained; X/Y calibration is incomplete.
*/
#include <Wire.h>
#include <Adafruit_VL6180X.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
TwoWire imuWire(1);
SemaphoreHandle_t serialMutex;
Adafruit_VL6180X vl = Adafruit_VL6180X();
int KAYITLI_OFFSET = 40;


#include <math.h>
#include <stdint.h>
struct Sample {float ax,ay,az,gx,gy,gz;uint32_t time;};

// Body-to-world quaternion; world +Z points up.
// Mahony-style proportional accelerometer correction (Ki=0).
// Gyro bias is measured separately while still.
struct Orientation6D {
  float w=1,x=0,y=0,z=0;
  float lastCorrectionWeight=0;
  static constexpr float gravity=9.80665f;
  void normalize() {
    float n=sqrtf(w*w+x*x+y*y+z*z);
    w/=n;x/=n;y/=n;z/=n;
  }
  void init(float ax,float ay,float az) {
    float n=sqrtf(ax*ax+ay*ay+az*az);
    ax/=n;ay/=n;az/=n;
    // Quaternion rotating measured up direction to world +Z; yaw arbitrary.
    if(az < -0.9999f) {w=0;x=1;y=0;z=0;}
    else {w=1+az;x=ay;y=-ax;z=0;normalize();}
  }
  void integrate(float gx,float gy,float gz,float dt) {
    // q <- q * dq; gyro is rad/s in the sensor frame.
    float speed=sqrtf(gx*gx+gy*gy+gz*gz);
    float half=.5f*speed*dt;
    float scale=speed>1e-8f ? sinf(half)/speed : .5f*dt;
    float dw=cosf(half),dx=gx*scale,dy=gy*scale,dz=gz*scale;
    float nw=w*dw-x*dx-y*dy-z*dz;
    float nx=w*dx+x*dw+y*dz-z*dy;
    float ny=w*dy-x*dz+y*dw+z*dx;
    float nz=w*dz+x*dy-y*dx+z*dw;
    w=nw;x=nx;y=ny;z=nz;normalize();
  }
  void update(float ax,float ay,float az,float gx,float gy,float gz,float dt) {
    integrate(gx,gy,gz,dt);
    float n=sqrtf(ax*ax+ay*ay+az*az);
    lastCorrectionWeight=fmaxf(0,1-fabsf(n-gravity)/(.15f*gravity));
    if(n<1e-6f || lastCorrectionWeight<=0) return;
    ax/=n;ay/=n;az/=n;
    float vx=2*(x*z-w*y),vy=2*(y*z+w*x),vz=1-2*(x*x+y*y);
    // measured up cross predicted up, in the sensor frame.
    float ex=ay*vz-az*vy,ey=az*vx-ax*vz,ez=ax*vy-ay*vx;
    float gain=.8f*lastCorrectionWeight;
    integrate(gain*ex,gain*ey,gain*ez,dt);
  }
  void linearWorld(float ax,float ay,float az,float &lx,float &ly,float &lz) const {
    lx=(1-2*(y*y+z*z))*ax+2*(x*y-w*z)*ay+2*(x*z+w*y)*az;
    ly=2*(x*y+w*z)*ax+(1-2*(x*x+z*z))*ay+2*(y*z-w*x)*az;
    lz=2*(x*z-w*y)*ax+2*(y*z+w*x)*ay+(1-2*(x*x+y*y))*az-gravity;
  }
  float rollDeg() const {return atan2f(2*(w*x+y*z),1-2*(x*x+y*y))*57.2957795f;}
  float pitchDeg() const {return asinf(fmaxf(-1,fminf(1,2*(w*y-z*x))))*57.2957795f;}
};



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

bool imuWriteReg(uint8_t reg,uint8_t value) {
  imuWire.beginTransmission(ADDR);imuWire.write(reg);imuWire.write(value);
  return imuWire.endTransmission()==0;
}
bool readReg(uint8_t reg,uint8_t *b,uint8_t n) {
  imuWire.beginTransmission(ADDR);imuWire.write(reg);
  if(imuWire.endTransmission(false)!=0) return false;
  if(imuWire.requestFrom(ADDR,n,true)!=n) return false;
  for(int i=0;i<n;++i)b[i]=imuWire.read();
  return true;
}
int16_t signedWord(uint8_t hi,uint8_t lo){return (int16_t)(((uint16_t)hi<<8)|lo);}
bool readSample(Sample &s);
bool waitSample(uint32_t &next,Sample &s);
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
  Serial.println("IMU,t_abs_us,t_test_us,evre,ax_g,ay_g,az_cal_g,gx_dps,gy_dps,gz_dps,roll_deg,pitch_deg,lin_x_ms2,lin_y_ms2,lin_z_ms2");
  Serial.flush();count=0;due=micros()+PERIOD_US;startTime=due;previous=due-PERIOD_US;running=true;
}
void imuSetup(){
  Serial.begin(115200);delay(1000);imuWire.begin(25,26);imuWire.setClock(100000);imuWire.setTimeOut(50);
  uint8_t id;bool ok=readReg(0x75,&id,1)&&id==0x74;
  if(!ok){Serial.println("# Beklenen 0x74 kimligi okunamadi.");while(true)delay(1000);}
  ok=imuWriteReg(0x6B,0x80);delay(200);ok=ok&&imuWriteReg(0x6B,0x01);delay(100);
  ok=ok&&imuWriteReg(0x6C,0x00)&&imuWriteReg(0x1C,0x00)&&imuWriteReg(0x1B,0x00)&&
     imuWriteReg(0x1D,0x04)&&imuWriteReg(0x1A,0x04)&&imuWriteReg(0x19,0x09);
  uint8_t aconf,gconf;
  ok=ok&&readReg(0x1C,&aconf,1)&&readReg(0x1B,&gconf,1)&&((aconf&0x18)==0)&&((gconf&0x1B)==0);
  if(!ok){Serial.println("# Sensor ayarlari dogrulanamadi.");while(true)delay(1000);}
  delay(200);
  Serial.println("# BAS_BIRAK_KAYIT_V1 HAZIR. Baslat: 1. Durdur: 0. Seri hiz:115200.");
  Serial.println("# Bu test mesafe hesaplamaz. Kalibrasyon sirasinda sabit tut.");
}
void imuLoop(){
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
    Serial.print("IMU,");Serial.print(s.time);Serial.print(",");
    Serial.print(s.time-startTime);Serial.print(",");
    Serial.print(count<=500?"SABIT":(count<=2500?"BAS_BIRAK":"SABIT_SON"));
    Serial.print(",");Serial.print(s.ax/G,4);Serial.print(",");Serial.print(s.ay/G,4);Serial.print(",");Serial.print(s.az/G,4);
    Serial.print(",");Serial.print(gx,3);Serial.print(",");Serial.print(gy,3);Serial.print(",");Serial.print(gz,3);
    Serial.print(",");Serial.print(orientation.rollDeg(),2);Serial.print(",");Serial.print(orientation.pitchDeg(),2);
    Serial.print(",");Serial.print(lx,4);Serial.print(",");Serial.print(ly,4);Serial.print(",");Serial.println(lz,4);
  }
  if(count==500)Serial.println("# SIMDI BAS-BIRAK: 20 saniye duzenli bas ve tamamen birak.");
  if(count==2500)Serial.println("# DUR: sungeri tamamen birak ve son 5 saniye sabit tut.");
  if(count>=3000){running=false;Serial.println("# BITTI. Kaydin tamamini gonder.");}
}



// Original VL6180X register writes, settings and read method retained.
void writeReg(uint16_t reg, uint8_t val) {
  Wire.beginTransmission(0x29);
  Wire.write((reg >> 8) & 0xFF);
  Wire.write(reg & 0xFF);
  Wire.write(val);
  Wire.endTransmission();
}
void distanceSetup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  if (!vl.begin()) {
    Serial.println("VL6180X bulunamadı!");
    while (1) delay(1000);
  }
  Serial.println("VL6180X hazır.");
  writeReg(0x0024, 0x00);
  writeReg(0x0024, (uint8_t)(KAYITLI_OFFSET & 0xFF));
  Serial.print("Offset uygulandı: ");
  Serial.println(KAYITLI_OFFSET);
}
void distanceLoop() {
  uint32_t tofStart = micros();
  uint8_t range = vl.readRange();
  uint32_t tofEnd = micros();
  uint8_t status = vl.readRangeStatus();
  // Lock only printing, never the distance measurement or delay.
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  // Timestamp bounds bracket the blocking range call; not exact exposure time.
  Serial.print("TOF,");Serial.print(tofStart);Serial.print(",");
  Serial.print(tofEnd);Serial.print(",status=");Serial.print(status);Serial.print(" | ");
  if (status == VL6180X_ERROR_NONE) {
    Serial.print("Offset: "); Serial.print(KAYITLI_OFFSET);
    Serial.print(" | Mesafe: ");
    Serial.print(range);
    Serial.println(" mm");
  } else {
    Serial.println("Ölçüm hatası / menzil dışı");
  }
  xSemaphoreGive(serialMutex);
  delay(100);
}
void distanceTask(void *) {
  for (;;) distanceLoop();
}
void setup() {
  // Buffer output bursts so phase messages do not block 100 Hz sampling.
  Serial.setTxBufferSize(4096);
  serialMutex = xSemaphoreCreateMutex();
  if (!serialMutex) {
    Serial.begin(115200);
    Serial.println("# Bellek hatasi. Yeniden baslat.");
    while (true) delay(1000);
  }
  distanceSetup();
  imuSetup();
  Serial.println("# ORTAK TEST: VL SDA21/SCL22; IMU SDA25/SCL26.");
  Serial.println("# Mesafe surekli okunur. 30 saniyelik bas-birak kaydi icin 1 gonder.");
  Serial.println("# Kalibrasyon sirasinda mesafe yazdirma bekletilir.");
  Serial.println("# IMU: 100 Hz isleme, 20 Hz kayit. TOF: okuma baslangic/bitis zamani us.");
  Serial.println("# Sira: hazirlik/kalibrasyon, 5 s sabit, 20 s bas-birak, 5 s sabit.");
  if (xTaskCreatePinnedToCore(distanceTask, "VL6180X", 4096, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("# Mesafe gorevi baslatilamadi.");
    while (true) delay(1000);
  }
}
void loop() {
  // Same 100 Hz orientation test. Serialize complete output groups.
  if (Serial.available() || (running && (int32_t)(micros()-due)>=0)) {
    xSemaphoreTake(serialMutex, portMAX_DELAY);
    imuLoop();
    xSemaphoreGive(serialMutex);
  } else {
    delay(1);
  }
}

