#pragma once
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

