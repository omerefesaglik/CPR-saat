/*
  ESP32 + WHO_AM_I 0x74 IMU, experimental fixed-orientation WFLC.
  Source: Tan et al., DOI 10.1109/JSEN.2008.917488, Eqs. 1-9.
  NOT author-provided code, NOT a clinically validated CPR depth meter.
  Adaptations: automatic initial frequency search; one-harmonic frequency
  tracker and three-harmonic second FLC; adaptive DC nuisance terms;
  quality/timing gates and model-cycle peak-to-peak output.
  Only Z acceleration is used. Gyroscope orientation compensation is absent.
*/
#include <Wire.h>
#include <math.h>

constexpr uint8_t ADDR = 0x68;
constexpr float PI2 = 6.283185307179586f;
constexpr float DT = 0.01f;
constexpr uint32_t PERIOD_US = 10000;
constexpr float G0 = 9.80665f;
constexpr float Z_OFFSET = -0.100824f;
constexpr float Z_SCALE = 1.014038f;
constexpr int HARMONICS = 3;
constexpr int SEED_N = 800;
constexpr float F_MIN = 0.40f;
constexpr float F_MAX = 4.00f;
// Engineering starting values, not numerical settings reported by the paper.
constexpr float MU_FREQ = 0.00003f;
constexpr float MU_TRACK = 0.01f;
constexpr float MU_FLC = 0.005f;
constexpr float MU_DC = 0.001f;

float seedData[SEED_N];
float phase = 0, omega = 0;
float trackSin = 0, trackCos = 0, trackDC = 0;
float ws[HARMONICS] = {}, wc[HARMONICS] = {}, modelDC = 0;
float gravityReference = 0, aMean = 0, aVar = 0, errPower = 0;
float lastPosition = 0;
float lastPrediction = 0, lastFrequency = 0;
float rawX=0, rawY=0, rawZ=0;
uint32_t sampleTime=0, liveStart=0;
bool running = false;
uint32_t due = 0, liveCount = 0;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADDR); Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool readReg(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADDR, count, true) != count) return false;
  for (uint8_t i=0; i<count; ++i) data[i] = Wire.read();
  return true;
}
int16_t word16(uint8_t hi, uint8_t lo) {
  return (int16_t)(((uint16_t)hi << 8) | lo);
}
// Return false on read failure or near saturation on ANY axis.
bool acceleration(float &z) {
  uint8_t b[6];
  sampleTime=micros();
  if (!readReg(0x3B, b, 6)) return false;
  int16_t raw[3];
  for (int i=0; i<3; ++i) {
    raw[i] = word16(b[2*i], b[2*i+1]);
    if (raw[i] > 32000 || raw[i] < -32000) return false;
  }
  rawX=raw[0]/16384.0f; rawY=raw[1]/16384.0f; rawZ=raw[2]/16384.0f;
  z = ((rawZ - Z_OFFSET)/Z_SCALE)*G0;
  return true;
}
void fail(const char *message) {
  running = false;
  Serial.println(message);
  Serial.println("# Duzeltip yeni deneme icin 1 gonder.");
}
bool timedRead(uint32_t &next, float &value) {
  while ((int32_t)(micros()-next)<0) delayMicroseconds(50);
  if ((uint32_t)(micros()-next)>3000) return false;
  next += PERIOD_US;
  return acceleration(value);
}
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
  lastPrediction=prediction; lastFrequency=omega/(PI2*DT);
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
float initialFrequency(float &quality, float &rms) {
  // Frequency only: detrended least-squares sinusoid scan.
  // No target distance or known motion amplitude is used here.
  float mean=0, slopeSum=0, timeSq=0;
  for (int k=0;k<SEED_N;++k) {
    float t=(k-(SEED_N-1)*0.5f)*DT;
    mean+=seedData[k]; slopeSum+=t*seedData[k]; timeSq+=t*t;
  }
  mean/=SEED_N;
  float slope=slopeSum/timeSq, energy=0;
  // Keep original data for chronological replay.
  float bestGain=-1, bestF=F_MIN;
  for (int k=0;k<SEED_N;++k) {
    float t=(k-(SEED_N-1)*0.5f)*DT;
    float y=seedData[k]-mean-slope*t; energy+=y*y;
  }
  rms=sqrtf(energy/SEED_N);
  for (int fi=0;fi<=360;++fi) {
    float f=F_MIN+fi*0.01f, sd=sinf(PI2*f*DT), cd=cosf(PI2*f*DT);
    float s=0,c=1,ss=0,cc=0,sc=0,ys=0,yc=0,sumS=0,sumC=0;
    for (int k=0;k<SEED_N;++k) {
      float t=(k-(SEED_N-1)*0.5f)*DT;
      float y=seedData[k]-mean-slope*t;
      ss+=s*s;cc+=c*c;sc+=s*c;ys+=y*s;yc+=y*c;sumS+=s;sumC+=c;
      float ns=s*cd+c*sd; c=c*cd-s*sd; s=ns;
    }
    ss-=sumS*sumS/SEED_N;cc-=sumC*sumC/SEED_N;sc-=sumS*sumC/SEED_N;
    float det=ss*cc-sc*sc;
    if (det<=1e-6f) continue;
    float bs=(ys*cc-yc*sc)/det, bc=(yc*ss-ys*sc)/det;
    float gain=bs*ys+bc*yc;
    if (gain>bestGain) {bestGain=gain;bestF=f;}
  }
  quality=energy>1e-8f ? bestGain/energy : 0;
  return bestF;
}
// D rows contain raw acceleration BEFORE Z calibration, plus model input/output.
// No target displacement is provided to the estimator.
void diagnosticRow(char stage, uint32_t timeUs, float input) {
  Serial.print("D,");Serial.print(stage);Serial.print(",");Serial.print(timeUs);
  Serial.print(",");Serial.print(rawX,5);
  Serial.print(",");Serial.print(rawY,5);
  Serial.print(",");Serial.print(rawZ,5);
  Serial.print(",");Serial.print(input,5);
  Serial.print(",");
  if(stage=='L') {
    Serial.print(lastPrediction,5);Serial.print(",");Serial.println(lastFrequency,4);
  } else Serial.println("nan,nan");
}
void startTrial() {
  running=false;
  Serial.println("# Sensor yuzeyi yatay, Z yukari olsun. 3 saniye sonra sabit olcum.");
  Serial.flush(); delay(3000);
  Serial.println("# SABIT TUT: 2 saniye."); Serial.flush();
  uint32_t next=micros()+PERIOD_US;
  float mean=0,m2=0;
  for (int n=1;n<=200;++n) {
    float z;
    if (!timedRead(next,z)) {fail("# Okuma, zamanlama veya olcum siniri hatasi.");return;}
    float delta=z-mean;mean+=delta/n;m2+=delta*(z-mean);
  }
  float sd=sqrtf(m2/199);
  if (sd>0.01f*G0 || mean<0.8f*G0 || mean>1.2f*G0) {
    fail("# Sabit olcum uygun degil. Z yukari ve sensor hareketsiz olmali."); return;
  }
  gravityReference=mean;
  Serial.println("# HAREKET ET: 8 saniye duzenli bas-birak; sonra da ayni ritimde devam et.");
  Serial.println("# D,stage,t_us,ax_raw_g,ay_raw_g,az_raw_g,input_m_s2,model_m_s2,model_f_Hz");
  Serial.print("# gravityReference_m_s2: ");Serial.println(gravityReference,6);
  Serial.flush();next=micros()+PERIOD_US;
  uint32_t seedStart=next;
  for (int k=0;k<SEED_N;++k) {
    float z;
    if (!timedRead(next,z)) {fail("# Okuma, zamanlama veya olcum siniri hatasi.");return;}
    seedData[k]=z-gravityReference;
    diagnosticRow('S',sampleTime-seedStart,seedData[k]);
  }
  uint32_t lastSeedTime=sampleTime;
  float quality,rms;
  float frequency=initialFrequency(quality,rms);
  Serial.print("# Baslangic frekansi Hz: ");Serial.println(frequency,3);
  Serial.print("# Baslangic model uyumu: ");Serial.println(quality,3);
  if (quality<0.15f || rms<0.04f || frequency<=F_MIN+0.01f || frequency>=F_MAX-0.01f) {
    fail("# Belirgin, bant icinde tekrar bulunamadi. Daha duzenli hareketle tekrar dene.");return;
  }
  resetModel(frequency);
  for (int k=0;k<SEED_N;++k) modelStep(seedData[k]);
  // Account for time spent searching and replaying before live sampling.
  Serial.println("# DEVAM ET: 25 saniye daha. Kayit otomatik bitecek. Ilk 5 saniye ALISIYOR.");
  Serial.println("# R,t_s,durum,f_Hz,z_model_cm,aciklik_cm,uyum");
  Serial.flush();liveCount=0;running=true;due=micros()+PERIOD_US;
  liveStart=due;
  float extraSamples=(uint32_t)(due-lastSeedTime)/10000.0f-1.0f;
  phase=fmodf(phase+omega*extraSamples,PI2);
}
void setup() {
  Serial.begin(115200);delay(1000);
  Wire.begin(21,22);Wire.setClock(100000);Wire.setTimeOut(50);
  uint8_t id;
  if (!readReg(0x75,&id,1) || id!=0x74) {
    Serial.println("# Beklenen kimlik 0x74 okunamadi.");while(true)delay(1000);
  }
  bool ok=writeReg(0x6B,0x80);delay(200);
  ok=ok && writeReg(0x6B,0x01);delay(100);
  ok=ok && writeReg(0x6C,0x00) && writeReg(0x1C,0x00) &&
     writeReg(0x1D,0x04) && writeReg(0x1A,0x03) && writeReg(0x19,0x09);
  uint8_t config;
  ok=ok && readReg(0x1C,&config,1) && ((config&0x18)==0);
  if (!ok) {Serial.println("# Sensor ayarlanamadi.");while(true)delay(1000);}
  delay(200);
  Serial.println("# WFLC_TANI_V3 HAZIR. Baslat: 1 + Enter. Durdur: 0 + Enter.");
  Serial.println("# Sabit yonelimli deney; bilek donusu duzeltilmez.");
}
void loop() {
  if (Serial.available()) {
    char c=Serial.read();
    if (c=='0') {running=false;Serial.println("# DURDU. Tekrar baslatmak icin 1.");}
    if (c=='1' && !running) startTrial();
  }
  if (!running) return;
  if ((int32_t)(micros()-due)<0) return;
  if ((uint32_t)(micros()-due)>3000) {fail("# Zamanlama aksadi; model durduruldu.");return;}
  due+=PERIOD_US;
  float z;
  if (!acceleration(z)) {fail("# Okuma hatasi veya +/-2g sinirina yaklasma.");return;}
  float position=modelStep(z-gravityReference);
  ++liveCount;
  diagnosticRow('L',sampleTime-liveStart,z-gravityReference);
  if(liveCount>=2500) {
    running=false;
    Serial.println("# BITTI: 25 saniyelik canli tani kaydi tamamlandi. Artik durabilirsin.");
    return;
  }
  if (liveCount%10!=0) return;
  float quality=aVar>1e-8f ? 1-errPower/aVar : -1;
  float f=omega/(PI2*DT);
  bool usable=liveCount>=500 && quality>0.5f && aVar>0.0016f && f>F_MIN+0.01f && f<F_MAX-0.01f;
  Serial.print("R,");Serial.print(liveCount*DT,1);Serial.print(",");
  Serial.print(liveCount<500?"ALISIYOR":(usable?"TAHMIN":"UYUM_DUSUK"));
  Serial.print(",");Serial.print(f,3);Serial.print(",");
  if (usable) {Serial.print(position*100,3);Serial.print(",");Serial.print(cycleSpanCm(),3);}
  else Serial.print("nan,nan");
  Serial.print(",");Serial.println(quality,3);
}


