"""Replay one pre/run/post capture. No BLE access or actuation.
The tachometers only delimit the interval, and give a separate odometry comparison.
"""
import csv,sys
from pathlib import Path
import numpy as np
from imu_static_replay import integrate
src=Path(sys.argv[1])
with src.open(encoding='utf8') as f:
    rows=list(csv.DictReader(f))
def fields(*names):
    return np.array([[int(r[k]) for k in names] for r in rows],float)
t=fields("t_ms").ravel()/1000
assert np.all(np.diff(t)>0)
xyz=fields("ax","ay","az")
ref=np.array([r["phase"]=="pre" for r in rows])
rpm=fields('rpm1','rpm2','rpm3','rpm4')
moving=np.nonzero((rpm!=0).any(axis=1))[0]
i,j=moving[0]-1,moving[-1]+1
assert i>=0 and j<len(t) and ref.sum()>=5
bias=xyz[ref].mean(axis=0)
pose=fields('x_mm','y_mm')
yaw=fields('yaw_cd').ravel()/100
heading=fields('h10').ravel()/10
k=np.nonzero(ref)[0][-1]
def rotate(v,deg):
    a=np.radians(deg)
    c,s=np.cos(a),np.sin(a)
    return np.stack([c*v[:,0]-s*v[:,1],s*v[:,0]+c*v[:,1]],axis=1)
encoder=rotate(pose-pose[k],-heading[k])
print('baseline',len(xyz[ref]),bias, 'g=',np.linalg.norm(bias)/8192)
print('enc end',encoder[-1],'min/max',encoder.min(axis=0),encoder.max(axis=0))
print('max heading error through stop',np.max(abs(yaw[k:j+1]-yaw[k])))
print('delta_counts_std',xyz[moving].std(axis=0,ddof=1))
def project(a,b,baseline,basic=False):
    ts=t[a:b+1]-t[a]
    dt=np.diff(ts)
    aa=(xyz[a:b+1,:2]-baseline[:2])*9806.65/8192
    # The chip's Z is down. Mirroring sensor y once gives a right-handed horizontal pair.
    # No assumed alignment between the car's forward axis and the sensor's X.
    if not basic:
        aa=rotate(aa*[1,-1],yaw[a:b+1]-yaw[a])
    r,v=integrate(ts,aa)
    # Test a constant acceleration correction forcing final velocity to zero.
    r_end=r-.5*(ts**2/ts[-1])[:,None]*v[-1]
    print(a,b,'T=%.3fs, N=%d, Hz=%.2f, maxdt=%.3fs'%(ts[-1],len(ts),len(dt)/ts[-1],dt.max()),'d_xy',r[-1].round(1),'norm',round(np.linalg.norm(r[-1]),1),'end speed',round(np.linalg.norm(v[-1]),1),'end-rest norm',round(np.linalg.norm(r_end[-1]),1))
    return np.column_stack((ts,encoder[a:b+1],np.linalg.norm(r,axis=1),np.linalg.norm(r_end,axis=1),r,r_end))
trace=project(i,j,bias)
np.savetxt(src.with_name(src.stem+'_replay.csv'),trace,delimiter=',',fmt='%.4f',comments='', header='t_s,encoder_fwd_mm,encoder_left_mm,imu_xy_norm_mm,imu_endrest_xy_norm_mm,imu_u_mm,imu_v_mm,rest_u_mm,rest_v_mm')
print('Diagnostics: no rotation; +/- one window sample; whole run')
project(i,j,bias,True)
project(i-1,j+1,bias)
project(i+1,j-1,bias)
project(k,len(t)-1,bias)
