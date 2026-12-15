"""Read-only offline integration of stationary BLE accelerometer samples.
CSV columns t_s_ble_mid, rtt_s, ax, ay, az, yaw_cd. Firmware nominal scale.
"""
import sys
from pathlib import Path
import numpy as np

def read_csv(path):
    d=np.loadtxt(path,delimiter=',',skiprows=1,ndmin=2)
    t=d[:,0]-d[0,0]
    assert t[-1]>2 and (np.diff(t)>0).all()
    return t,d[:,2:5],d

def integrate(t,acc):
    dt=np.diff(t)[:,None]
    v=np.vstack((np.zeros((1,acc.shape[1])),np.cumsum(.5*(acc[1:]+acc[:-1])*dt,axis=0)))
    r=np.vstack((np.zeros((1,acc.shape[1])),np.cumsum(.5*(v[1:]+v[:-1])*dt,axis=0)))
    return r,v

def replay(t,xyz,start,duration,cal=3):
    # Estimate only from samples strictly before the start of each replay.
    baseline=xyz[(t>=start-cal)&(t<start)].mean(axis=0)
    ts=np.r_[start,t[(t>start)&(t<start+duration)],start+duration]
    acc=np.column_stack([np.interp(ts,t,q) for q in xyz.T])-baseline
    r,v=integrate(ts,acc*9806.65/8192)
    return r[-1], v[-1]

if __name__=='__main__':
    src=Path(sys.argv[1])
    t,xyz,d=read_csv(src)
    print('n, seconds, average Hz, max dt',len(t),t[-1],(len(t)-1)/t[-1],np.max(np.diff(t)))
    print('mean (counts)',xyz.mean(axis=0),'mean norm (nominal g)',np.linalg.norm(xyz,axis=1).mean()/8192)
    print('XYZ stdev in mg',xyz.std(axis=0,ddof=1)*1000/8192)
    print('yaw change, deg', (d[-1,5]-d[0,5])/100)
    print('t(s), first replay XY(mm), XY norm(mm), windows, min / median / max XY norm(mm), median if end velocity constrained to zero')
    for T in (1,2,3,5,10,20):
        if t[-1]<3+T: continue
        samples=[replay(t,xyz,s,T) for s in np.arange(3,t[-1]-T+1e-6,.5)]
        r,v=np.array(samples).transpose(1,0,2)
        a=np.linalg.norm(r[:,:2],axis=1)
        print(T,r[0,:2].round(2),round(a[0],2),len(a),np.percentile(a,(0,50,100)).round(2),round(np.median(np.linalg.norm((r-v*T/2)[:,:2],axis=1)),2))
    if t[-1]>3.1:
        rows=[]
        for T in range(1, int(t[-1]-3)+1):
            p,v=replay(t,xyz,3,T)
            rows.append([T,*p,np.linalg.norm(p[:2]),*v])
        np.savetxt(src.with_name(src.stem+'_replay.csv'),np.array(rows),fmt='%.4f',delimiter=',',header='seconds,x_mm,y_mm,z_mm,xy_norm_mm,vx_mm_s,vy_mm_s,vz_mm_s',comments='')
