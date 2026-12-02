"""Offline harmonic least-squares diagnostic; NOT WFLC/BMFLC.
Usage: python harmonik_analiz.py input.txt --out results
Requires numpy. Input: timestamp(us), raw ax/ay/az(g), calibrated az(g).
No reference distance is used by the estimator. Assumes nearly fixed orientation.
"""
import argparse, json, re
from pathlib import Path
import numpy as np

def design(t, f, h):
    return np.column_stack([np.ones(len(t)), t] + [v for k in range(1,h+1) for v in (np.cos(2*np.pi*k*f*t), np.sin(2*np.pi*k*f*t))])

def fit(t, a, f, h):
    t=t-t.mean()
    X=design(t,f,h)
    b=np.linalg.lstsq(X,a,rcond=None)[0]
    pred=X@b
    baseline=np.column_stack([np.ones(len(t)),t])
    residual=a-baseline@np.linalg.lstsq(baseline,a,rcond=None)[0]
    denom=float(residual@residual)
    phase=np.linspace(0,1/f,4096,endpoint=False)
    disp=np.zeros_like(phase)
    for k in range(1,h+1):
        omega=2*np.pi*k*f
        disp-=(b[2*k]*np.cos(omega*phase)+b[2*k+1]*np.sin(omega*phase))/omega**2
    return dict(f_hz=float(f),harmonics=h,depth_cm=float(np.ptp(disp)*100),r2_detrended=float(1-np.sum((a-pred)**2)/denom) if denom>1e-20 else None,sse=float(np.sum((a-pred)**2))), pred, phase, disp

def search(t,a,h):
    # Broad exploratory range, not a CPR-rate prior.
    return min((fit(t,a,float(f),h)[0] for f in np.arange(.4,4.0001,.002)),key=lambda x:x['sse'])

def self_test():
    t=np.arange(600)/100
    f=1.2; w=2*np.pi*f
    # Known multi-harmonic displacement and its analytical acceleration.
    a= -w*w*.025*np.cos(w*t) -(2*w)**2*.004*np.sin(2*w*t) + .17 + .02*(t-t.mean())
    r,_,_,_=fit(t,a,f,2)
    p=np.linspace(0,1/f,4096,endpoint=False)
    expected=float(np.ptp(.025*np.cos(w*p)+.004*np.sin(2*w*p))*100)
    assert abs(r['depth_cm']-expected)<1e-8,(r,expected)
    recovered=search(t,a,1)
    # Separate single-harmonic test avoids conflating harmonic selection.
    pure=-w*w*.03*np.cos(w*t)+.2
    q=search(t,pure,1)
    assert abs(q['f_hz']-f)<.003 and abs(q['depth_cm']-6)<.02,q
    return {'multi_harmonic_expected_cm':expected,'multi_harmonic_recovered_cm':r['depth_cm'],'single_harmonic_expected_cm':6,'single_harmonic_recovered_cm':q['depth_cm']}

def main():
    ap=argparse.ArgumentParser();ap.add_argument('input');ap.add_argument('--out',default='results');args=ap.parse_args()
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    lines=Path(args.input).read_text(encoding='utf-8-sig').splitlines()
    rows=[list(map(float,l.split(','))) for l in lines if re.fullmatch(r'\d+,(?:-?\d+\.\d+,){3}-?\d+\.\d+',l.strip())]
    d=np.array(rows)
    if len(d)<100:raise ValueError('Insufficient samples')
    t=d[:,0]/1e6
    if np.any(np.diff(t)<=0):raise ValueError('Use one recording with increasing timestamps')
    a=d[:,4]*9.80665
    np.savetxt(out/'ivme_kaydi_02.csv',d,delimiter=',',header='t_us,ax_raw_g,ay_raw_g,az_raw_g,az_cal_g',comments='',fmt=['%.0f']+['%.5f']*4)
    result={'method':'Offline harmonic least squares; not adaptive WFLC/BMFLC; relative periodic displacement only. Offset and linear trend omitted from reconstructed displacement. No gyro compensation or filter amplitude correction.','synthetic_tests':self_test(),'samples':len(t),'dt_ms':{'min':float(np.min(np.diff(t))*1000),'max':float(np.max(np.diff(t))*1000),'mean':float(np.mean(np.diff(t))*1000)},'windows':[]}
    for lo,hi in [(2,8),(2,5),(5,8),(1,9)]:
        m=(t>=lo)&(t<hi);tt=t[m];aa=a[m]
        one=search(tt,aa,1);f=one['f_hz']
        fixed=[fit(tt,aa,f,h)[0] for h in [1,2,3,4]]
        free=[search(tt,aa,h) for h in [2,3]]
        result['windows'].append({'seconds':[lo,hi],'fixed_fundamental':fixed,'independently_refitted_frequency':free})
        if (lo,hi)==(2,8):
            r,pred,phase,disp=fit(tt,aa,f,3)
            np.savetxt(out/'model_karsilastirma.csv',np.column_stack([tt,aa,pred]),delimiter=',',header='time_s,measured_z_m_s2,three_harmonic_fit_m_s2',comments='')
    (out/'analiz_sonuclari.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
