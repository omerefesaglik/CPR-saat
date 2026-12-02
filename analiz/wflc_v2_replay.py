
import json, numpy as np
from pathlib import Path
PI=2*np.pi; DT=.01
class Model:
 def __init__(self,f):
  self.p=0.;self.w=PI*f*DT;self.ts=self.tc=self.dc=self.md=self.mean=self.var=self.ep=0.;self.ws=np.zeros(3);self.wc=np.zeros(3)
 def step(self,a):
  h=np.arange(1,4);sn=np.sin(h*self.p);cs=np.cos(h*self.p);e=a-(self.md+self.ws@sn+self.wc@cs);te=a-(self.dc+self.ts*sn[0]+self.tc*cs[0]);nw=np.clip(self.w+2e-5*te*(self.ts*cs[0]-self.tc*sn[0]),PI*.4*DT,PI*4*DT)
  self.ts+=.02*te*sn[0];self.tc+=.02*te*cs[0];self.dc+=.002*te;self.ws+=.01*e*sn;self.wc+=.01*e*cs;self.md+=.002*e
  d=a-self.mean;self.mean+=.005*d;self.var=.995*(self.var+.005*d*d);self.ep=.995*self.ep+.005*e*e;self.w=nw;self.p=(self.p+self.w)%PI
 def quality(self):return 1-self.ep/self.var if self.var>1e-8 else -1
 def span(self):
  p=np.arange(128)*PI/128
  return float(np.ptp(-sum((self.ws[i]*np.sin((i+1)*p)+self.wc[i]*np.cos((i+1)*p))/((i+1)*self.w/DT)**2 for i in range(3)))*100)
def search(a):
 y=a[::2];t=np.arange(len(y))*.02;best=(-1,None);en=np.sum((y-y.mean())**2)
 if en<1e-8:return 0,0,0
 for f in np.arange(.4,4.001,.01):
  X=np.column_stack([np.ones(len(t))]+[fun(PI*h*f*t) for h in range(1,4) for fun in (np.sin,np.cos)])
  coef=np.linalg.lstsq(X,y,rcond=None)[0];pred=X@coef;q=1-sum((pred-y)**2)/en
  if q>best[0]:best=(q,f)
 return best[1],best[0],float(np.sqrt(en/len(y)))
def replay(t,a):
 model=None;live=0;low=0;last=-10000;events=[];out=[]
 for k,x in enumerate(a):
  if model:model.step(x);live+=1;low=low+1 if model.quality()<.5 else 0
  if k>=599 and k-last>=200 and (model is None or low>=150):
   last=k;seed=a[k-599:k+1];f,q,rms=search(seed)
   if q>=.35 and rms>=.04 and .41<f<3.99:
    c=Model(f)
    for v in seed:c.step(v)
    if model is None or c.quality()>model.quality()+.1:
     model=c;live=low=0;events.append([float(t[k]),float(f),float(q)])
  if k%10==0 and model:
   ok=live>=100 and model.quality()>.5 and model.var>.0016 and .41<model.w/(PI*DT)<3.99
   out.append([float(t[k]),model.w/(PI*DT),model.span() if ok else None,model.quality()])
 return events,out
if __name__=='__main__':
 import argparse
 parser=argparse.ArgumentParser()
 parser.add_argument('input', type=Path)
 parser.add_argument('--out', type=Path, default=Path('wflc_v2_replay.json'))
 args=parser.parse_args()
 path=args.input
 r=[]
 for l in path.read_text(encoding='utf-8-sig').splitlines():
  v=l.split(',')
  if len(v)==11 and v[0]=='WFLC' and v[1].isdigit():r.append([float(v[2]),float(v[4])])
 r=np.array(r);t=np.arange(5,59.99,.01);a=np.interp(t,r[:,0],r[:,1]);events,out=replay(t,a)
 print('reseeds',events)
 valid=[v for v in out if v[2] is not None];print('valid',len(valid),'of',len(out))
 for lo,hi in [(15,25),(25,35),(35,45),(45,55),(55,60)]:
  v=[x for x in valid if lo<=x[0]<hi]
  print(lo,hi,'n',len(v),'depth median/range',([float(np.median([x[2] for x in v])),min(x[2] for x in v),max(x[2] for x in v)] if v else []))
 args.out.write_text(json.dumps({'limitation':'10 Hz log interpolated to100Hz; zero worker latency approximation; not hardware validation','events':events,'output':out},indent=2))
 # Known displacement 6cm peak-to-peak, independent synthetic acceleration.
 for f in [.6,1.2,2.0]:
  m=Model(f)
  for k in range(3000):m.step(-.03*(PI*f)**2*np.sin(PI*f*k*DT)+.04)
  assert abs(m.span()-6)<.15,(f,m.span())
 print('Synthetic 6cm periodic/DC-offset tests passed at0.6,1.2,2Hz')
