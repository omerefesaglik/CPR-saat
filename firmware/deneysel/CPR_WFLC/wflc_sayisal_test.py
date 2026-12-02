"""Numerical tests for the WFLC equations implemented in CPR_WFLC.ino.
These tests do not compile the firmware or validate physical depth accuracy.
"""
import json
from pathlib import Path
import numpy as np
DT=.01
class WFLC:
 def __init__(self,f):
  self.phase=0.; self.omega=2*np.pi*f*DT; self.w=np.zeros(2); self.v=np.zeros((3,2)); self.dc=0.; self.dc2=0.
 def step(self,a):
  basis=np.array([[np.sin(h*self.phase),np.cos(h*self.phase)] for h in range(1,4)])
  pred=self.dc2+np.sum(self.v*basis)
  pos=-np.sum(self.v*basis/(np.arange(1,4)[:,None]*self.omega/DT)**2)
  e=a-(self.dc+self.w@basis[0]); ev=a-pred
  om=np.clip(self.omega+2e-5*e*(self.w[0]*basis[0,1]-self.w[1]*basis[0,0]),2*np.pi*.4*DT,2*np.pi*4*DT)
  self.w+=.02*e*basis[0];self.dc+=.002*e
  self.v+=.01*ev*basis;self.dc2+=.002*ev
  self.omega=om;self.phase=(self.phase+om)%(2*np.pi)
  return pos
 def span(self):
  p=np.arange(128)*2*np.pi/128
  y=np.zeros(128)
  for i in range(3):
   h=i+1;y-=(self.v[i,0]*np.sin(h*p)+self.v[i,1]*np.cos(h*p))/(h*self.omega/DT)**2
  return float(np.ptp(y)*100)

def main():
 rng=np.random.default_rng(20261008);t=np.arange(9000)*DT;results=[]
 for name,f,seed,amp,second,noise,bias in [
 ('off_grid_slow',.626,.63,.025,0,0,0),
 ('two_harmonics',1.5,1.5,.018,.0015,0,0),
 ('noise_and_bias',2.,2.,.022,0,.015,.08),
 ('zero_input',1.,1.,0,0,0,0)]:
  w=2*np.pi*f
  truth=amp*np.cos(w*t)+second*np.sin(2*w*t)
  acceleration=-amp*w*w*np.cos(w*t)-second*(2*w)**2*np.sin(2*w*t)+bias+rng.normal(0,noise,len(t))
  model=WFLC(seed);out=np.array([model.step(v) for v in acceleration]);rmse=float(np.sqrt(np.mean((out[-1000:]-truth[-1000:])**2))*100)
  expected=float(np.ptp(truth[-1000:])*100);span=model.span()
  # Tolerances in centimetres; no fitting to user's approximately 6 cm.
  assert rmse<.15,(name,rmse)
  assert abs(span-expected)<.25,(name,span,expected)
  results.append(dict(test=name,expected_span_cm=expected,estimated_span_cm=span,steady_position_rmse_cm=rmse,final_frequency_hz=float(model.omega/(2*np.pi*DT))))
 Path('outputs/CPR_WFLC/sayisal_test_sonuclari.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
 print(json.dumps(results,indent=2))
if __name__=='__main__':main()
