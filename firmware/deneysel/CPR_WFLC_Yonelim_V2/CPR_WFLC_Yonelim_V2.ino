/*
  ESP32 + IMU WHO_AM_I 0x74 + independent VL6180X reference.
  Orientation-corrected acceleration -> WFLC + FLC -> periodic displacement.
  Independent adaptation of Tan et al., DOI 10.1109/JSEN.2008.917488.
  derinlik_cm = frozen model cycle peak-to-peak, NOT absolute position.
  No TOF value or target compression depth enters the inertial estimator.
  Z calibration approximate; X/Y not fully calibrated. Experimental output.
*/
#include <Wire.h>
#include <Adafruit_VL6180X.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>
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
  Serial.println("WFLC,t_abs_us,t_s,durum,ivme_ms2,f_Hz,konum_cm,derinlik_cm,uyum,roll_deg,pitch_deg");
  Serial.flush();count=0;due=micros()+PERIOD_US;startTime=due;previous=due-PERIOD_US;running=true;
}

// Tan et al., DOI 10.1109/JSEN.2008.917488, Eqs 1-9.
// Independent implementation: 1-harmonic WFLC + 3-harmonic FLC.
// Gyro-based gravity removal precedes this model. TOF never enters it.
constexpr float PI2 = 6.283185307179586f;
constexpr float DT = 0.01f;
constexpr int HARMONICS = 3;
constexpr int SEED_N = 600;
constexpr float F_MIN = 0.40f;
constexpr float F_MAX = 4.00f;
// Engineering starting values, not numerical settings reported by the paper.
constexpr float MU_FREQ = 0.00001f;
constexpr float MU_TRACK = 0.01f;
constexpr float MU_FLC = 0.005f;
constexpr float MU_DC = 0.001f;


struct WflcModel {
float phase = 0, omega = 0;
float trackSin = 0, trackCos = 0, trackDC = 0;
float ws[HARMONICS] = {}, wc[HARMONICS] = {}, modelDC = 0;
float aMean = 0, aVar = 0, errPower = 0;
float lastPosition = 0;

void resetModel(float frequency) {
  phase=0; omega=PI2*frequency*DT;
  trackSin=trackCos=trackDC=modelDC=0;
  for (int i=0;i<HARMONICS;++i) ws[i]=wc[i]=0;
  aMean=aVar=errPower=lastPosition=0;
}
float modelStep(float a) {
  float s[HARMONICS], c[HARMONICS];
  float prediction = modelDC, position = 0;
  for (int i=0;i<HARMONICS;++i) {
    s[i]=sinf((i+1)*phase); c[i]=cosf((i+1)*phase);
    float component=ws[i]*s[i]+wc[i]*c[i];
    prediction+=component;
    float angular=(i+1)*omega/DT;
    // Analytical integration: paper Eq. 8-9. DC is never integrated.
    position-=component/(angular*angular);
  }
  float trackerError=a-(trackDC+trackSin*s[0]+trackCos*c[0]);
  float error=a-prediction;
  // One-harmonic WFLC frequency update: Eq. 3.
  float nextOmega=omega+2*MU_FREQ*trackerError*
                   (trackSin*c[0]-trackCos*s[0]);
  nextOmega=fmaxf(PI2*F_MIN*DT,fminf(PI2*F_MAX*DT,nextOmega));
  // Tracker weights: Eq. 4. Second FLC weights: Eq. 5-6.
  trackSin+=2*MU_TRACK*trackerError*s[0];
  trackCos+=2*MU_TRACK*trackerError*c[0];
  trackDC+=2*MU_DC*trackerError;
  for (int i=0;i<HARMONICS;++i) {
    ws[i]+=2*MU_FLC*error*s[i]; wc[i]+=2*MU_FLC*error*c[i];
  }
  modelDC+=2*MU_DC*error;
  float delta=a-aMean;
  aMean+=0.005f*delta;
  aVar=0.995f*(aVar+0.005f*delta*delta);
  errPower=0.995f*errPower+0.005f*error*error;
  // Basis at next sample uses newly updated frequency.
  omega=nextOmega; phase+=omega;
  if (phase>=PI2) phase-=PI2;
  lastPosition=position;
  return position;
}
float cycleSpanCm() {
  // Peak-to-peak of ONE frozen model cycle, not travelled distance.
  float low=1e9f, high=-1e9f;
  for (int j=0;j<128;++j) {
    float p=PI2*j/128.0f, y=0;
    for (int i=0;i<HARMONICS;++i) {
      float angular=(i+1)*omega/DT;
      y-=(ws[i]*sinf((i+1)*p)+wc[i]*cosf((i+1)*p))/(angular*angular);
    }
    low=fminf(low,y); high=fmaxf(high,y);
  }
  return (high-low)*100;
}

};

float modelQuality(const WflcModel &m);
WflcModel liveModel, candidateModel;
QueueHandle_t modelReadyQueue;
bool modelBuilding=false, modelReady=false, candidateReceived=false;
float recentData[SEED_N], seedData[SEED_N], pendingData[512];
int ringNext=0, ringSize=0, pendingCount=0, replayIndex=0, liveSteps=0, lowSteps=0;
uint32_t motionSamples=0,lastSearch=0;
float seedQuality=0,seedRms=0,seedFrequency=0;

// Seven coefficients: DC and sin/cos of three harmonics.
bool solveSeven(float a[7][8],float x[7]) {
  for(int c=0;c<7;++c){
    int pivot=c;
    for(int r=c+1;r<7;++r)if(fabsf(a[r][c])>fabsf(a[pivot][c]))pivot=r;
    if(fabsf(a[pivot][c])<1e-6f)return false;
    for(int j=c;j<8;++j){float v=a[c][j];a[c][j]=a[pivot][j];a[pivot][j]=v;}
    float d=a[c][c];for(int j=c;j<8;++j)a[c][j]/=d;
    for(int r=0;r<7;++r)if(r!=c){float m=a[r][c];for(int j=c;j<8;++j)a[r][j]-=m*a[c][j];}
  }
  for(int i=0;i<7;++i)x[i]=a[i][7];
  return true;
}
float initialFrequency(float &quality,float &rms) {
  // Only acceleration is read. 50 Hz search samples, 100 Hz model replay.
  const int n=SEED_N/2;
  float sum=0,sq=0;
  for(int k=0;k<SEED_N;k+=2){sum+=seedData[k];sq+=seedData[k]*seedData[k];}
  float energy=sq-sum*sum/n;
  rms=sqrtf(fmaxf(0,energy/n));quality=0;
  if(energy<1e-8f)return F_MIN;
  float best=-1e9f,bestF=F_MIN;
  for(int fi=0;fi<=360;++fi){
    float f=F_MIN+fi*.01f,sd=sinf(PI2*f*DT*2),cd=cosf(PI2*f*DT*2);
    float sn=0,cs=1,m[7][8]={},rhs[7]={};
    for(int k=0;k<SEED_N;k+=2){
      float sn2=2*sn*cs,cs2=cs*cs-sn*sn;
      float v[7]={1,sn,cs,sn2,cs2,sn2*cs+cs2*sn,cs2*cs-sn2*sn};
      for(int i=0;i<7;++i){
        rhs[i]+=v[i]*seedData[k];
        for(int j=0;j<7;++j)m[i][j]+=v[i]*v[j];
      }
      float ns=sn*cd+cs*sd;cs=cs*cd-sn*sd;sn=ns;
    }
    for(int i=0;i<7;++i)m[i][7]=rhs[i];
    float coef[7];
    if(solveSeven(m,coef)){
      float fitted=0;for(int i=0;i<7;++i)fitted+=coef[i]*rhs[i];
      float q=1-(sq-fitted)/energy;
      if(q>best){best=q;bestF=f;}
    }
    // Let distance task and watchdog run on core 0 during search.
    if(fi%8==0)vTaskDelay(1);
  }
  quality=fmaxf(0,fminf(1,best));return bestF;
}
float modelQuality(const WflcModel &m){return m.aVar>1e-8f?1-m.errPower/m.aVar:-1;}
void modelWorker(void *){
  seedFrequency=initialFrequency(seedQuality,seedRms);
  uint8_t ok=seedQuality>=.35f && seedRms>=.04f && seedFrequency>F_MIN+.01f && seedFrequency<F_MAX-.01f;
  if(ok){
    candidateModel.resetModel(seedFrequency);
    for(int k=0;k<SEED_N;++k)candidateModel.modelStep(seedData[k]);
  }
  xQueueSend(modelReadyQueue,&ok,portMAX_DELAY);
  vTaskDelete(nullptr);
}
void pollModel(){
  if(!modelBuilding)return;
  if(!candidateReceived){
    uint8_t ok;
    if(xQueueReceive(modelReadyQueue,&ok,0)!=pdTRUE)return;
    if(!ok || !running){modelBuilding=false;return;}
    candidateReceived=true;replayIndex=0;
  }
  // Bounded replay avoids pausing the 100 Hz sensor loop.
  for(int n=0;n<8 && replayIndex<pendingCount;++n)
    candidateModel.modelStep(pendingData[replayIndex++]);
  if(replayIndex<pendingCount)return;
  if(!modelReady || modelQuality(candidateModel)>modelQuality(liveModel)+.1f){
    liveModel=candidateModel;modelReady=true;liveSteps=lowSteps=0;
    Serial.print("# RITIM GUNCELLENDI: Hz=");Serial.print(seedFrequency,3);
    Serial.print(" pencere_uyumu=");Serial.println(seedQuality,3);
  }
  modelBuilding=false;candidateReceived=false;
}
void feedModel(float a){
  ++motionSamples;
  recentData[ringNext]=a;ringNext=(ringNext+1)%SEED_N;if(ringSize<SEED_N)++ringSize;
  if(modelReady){
    liveModel.modelStep(a);++liveSteps;
    lowSteps=modelQuality(liveModel)<.5f?lowSteps+1:0;
  }
  if(modelBuilding){
    if(pendingCount>=512){stopError("# Frekans aramasi cok uzun surdu.");return;}
    pendingData[pendingCount++]=a;return;
  }
  if(ringSize<SEED_N || (uint32_t)(motionSamples-lastSearch)<200 || (modelReady && lowSteps<150))return;
  for(int k=0;k<SEED_N;++k)seedData[k]=recentData[(ringNext+k)%SEED_N];
  lastSearch=motionSamples;pendingCount=replayIndex=0;candidateReceived=false;modelBuilding=true;
  if(xTaskCreatePinnedToCore(modelWorker,"WFLC_reseed",6144,nullptr,1,nullptr,0)!=pdPASS){
    modelBuilding=false;stopError("# WFLC gorevi baslatilamadi.");
  }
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
  Serial.println("# WFLC_YONELIM_V2 HAZIR. Baslat: 1. Durdur: 0. Seri hiz:115200.");
  Serial.println("# Deneysel WFLC: derinlik_cm modelin tepe-tepe acikligidir. Kalibrasyonda sabit tut.");
}

void imuLoop(){
  pollModel();
  if(Serial.available()){
    char c=Serial.read();
    if(c=='0'){running=false;Serial.println("# DURDU");}
    if(c=='1'&&!running){
      if(modelBuilding){Serial.println("# Model gorevi bitince tekrar 1 gonder.");return;}
      modelReady=false;candidateReceived=false;
      ringNext=ringSize=pendingCount=replayIndex=liveSteps=lowSteps=0;
      motionSamples=lastSearch=0;
      beginTest();
    }
  }
  if(!running || (int32_t)(micros()-due)<0)return;
  if((uint32_t)(micros()-due)>3000){stopError("# ZAMANLAMA GECIKMESI");return;}
  due+=PERIOD_US;Sample s;
  if(!readSample(s)){stopError(readError);return;}
  float dt=(uint32_t)(s.time-previous)*1e-6f;previous=s.time;
  if(dt<.005f || dt>.015f){stopError("# Ornek araligi uygun degil.");return;}
  float gx=s.gx-biasX,gy=s.gy-biasY,gz=s.gz-biasZ;
  orientation.update(s.ax,s.ay,s.az,gx*DEG_TO_RAD_F,gy*DEG_TO_RAD_F,gz*DEG_TO_RAD_F,dt);
  float lx,ly,lz;orientation.linearWorld(s.ax,s.ay,s.az,lx,ly,lz);
  ++count;
  // Short 100 Hz record (~3 kB/s) retains the input used by the estimator.
  Serial.print("A,");Serial.print(s.time);Serial.print(",");Serial.println(lz,5);
  if(count>500)feedModel(lz);
  if(!running)return;
  if(count%10==0){
    float quality=modelReady ? modelQuality(liveModel) : -1;
    float f=modelReady?liveModel.omega/(PI2*DT):0;
    bool usable=modelReady && liveSteps>=100 && quality>.5f && liveModel.aVar>.0016f &&
                f>F_MIN+.01f && f<F_MAX-.01f;
    const char *state=count<=500?"SABIT":(!modelReady?"RITIM_OGRENIYOR":
                     (liveSteps<100?"ALISIYOR":(usable?"TAHMIN":"UYUM_DUSUK")));
    Serial.print("WFLC,");Serial.print(s.time);Serial.print(",");
    Serial.print((s.time-startTime)*1e-6f,2);Serial.print(",");Serial.print(state);
    Serial.print(",");Serial.print(lz,5);Serial.print(",");
    if(modelReady)Serial.print(f,3);else Serial.print("nan");
    Serial.print(",");
    if(usable){Serial.print(liveModel.lastPosition*100,3);Serial.print(",");Serial.print(liveModel.cycleSpanCm(),3);}
    else Serial.print("nan,nan");
    Serial.print(",");Serial.print(quality,3);
    Serial.print(",");Serial.print(orientation.rollDeg(),2);
    Serial.print(",");Serial.println(orientation.pitchDeg(),2);
  }
  if(count==500)Serial.println("# BAS-BIRAK: 55 saniye ayni ritimde devam et. Ilk 6 saniye ritim ogrenilir; uyum dusunce yeniden aranir.");
  if(count>=6000){running=false;Serial.println("# BITTI. Kaydin tamamini gonder.");}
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
    Serial.println("VL6180X bulunamadÄ±!");
    while (1) delay(1000);
  }
  Serial.println("VL6180X hazÄ±r.");
  writeReg(0x0024, 0x00);
  writeReg(0x0024, (uint8_t)(KAYITLI_OFFSET & 0xFF));
  Serial.print("Offset uygulandÄ±: ");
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
    Serial.println("Ã–lÃ§Ã¼m hatasÄ± / menzil dÄ±ÅŸÄ±");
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
  modelReadyQueue=xQueueCreate(1,sizeof(uint8_t));
  if(!modelReadyQueue){Serial.begin(115200);Serial.println("# Kuyruk bellek hatasi");while(true)delay(1000);}
  distanceSetup();
  imuSetup();
  Serial.println("# ORTAK TEST: VL SDA21/SCL22; IMU SDA25/SCL26.");
  Serial.println("# Mesafe surekli okunur. 60 saniyelik WFLC testi icin 1 gonder.");
  Serial.println("# Kalibrasyon sirasinda mesafe yazdirma bekletilir.");
  Serial.println("# A:100 Hz ivme; WFLC:10 Hz sonuc; TOF:bagimsiz kontrol.");
  Serial.println("# Sira: hazirlik/kalibrasyon, 5 s sabit, 55 s duzenli bas-birak.");
  if (xTaskCreatePinnedToCore(distanceTask, "VL6180X", 4096, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("# Mesafe gorevi baslatilamadi.");
    while (true) delay(1000);
  }
}
void loop() {
  // Same 100 Hz orientation test. Serialize complete output groups.
  if (modelBuilding || Serial.available() || (running && (int32_t)(micros()-due)>=0)) {
    xSemaphoreTake(serialMutex, portMAX_DELAY);
    imuLoop();
    xSemaphoreGive(serialMutex);
    delay(1);
  } else {
    delay(1);
  }
}

