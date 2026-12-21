"""Report simulation accuracy separately from the controller's arrival condition."""
import sys,json,math
from pathlib import Path
import numpy as np
p=Path(sys.argv[1])
def meta(n):
    return json.loads((p/(n+'.json')).read_text())
def table(n):
    return np.loadtxt(p/(n+'.csv'),delimiter=',',ndmin=2)
v=meta('verification')
m=meta('metrics')
g=meta('geometry')
c=table('commands')
ref=table('reference')
s=table('sensor')
truth=np.genfromtxt(p/'truth.csv',names=True,encoding='utf8',delimiter=',',dtype=None)
boot=float((p/'time_origin.txt').read_text())
t=truth['t']-boot
ix=np.argmin(abs(t))
assert abs(t[ix])<1e-6 and np.max(abs(t[ix:]-ref[:,0]))<1e-6
assert np.max(abs(s[:,0]-ref[:,0]))<1e-6
assert np.max(abs(np.diff(truth['z'][ix:])-np.diff(ref[:,3])))<1e-6
climb=truth['phase'][ix:]=='climb'
separation=float(np.max(abs((s[:,3]-ref[:,3])[climb])))
f=table('fc')
assert np.all(np.diff(f[:,0])>0)
start,_,_,_,_,z=np.loadtxt(p/'mission.txt')
u=f[(f[:,0]>=start)&(f[:,0]<=c[-1,0])]
d=u[:,1:4]-np.column_stack([np.interp(u[:,0],ref[:,0],a) for a in ref[:,1:4].T])
h=np.linalg.norm(d[:,:2],axis=1)
rms3=float(np.sqrt(np.mean(np.sum(d*d,axis=1))))
assert abs(np.hypot(m['xy_rmse_m'],m['z_rmse_m'])-rms3)<.001
body=truth['phase']=='track'
alt=truth['z'][body]-truth['z'][ix]
xy=math.hypot(m['truth_xyz_m'][0]-100,m['truth_xyz_m'][1])
xyz=math.hypot(xy,float(alt[-1]-z))
odom,cloud=np.max(c[:,-2:],axis=0)
details=dict(camera=g['camera'],profile=m['profile'],seed=m['seed'],true_goal_xy_m=xy,true_goal_3d_m=xyz,
        rms3d_m=rms3,horizontal_max_m=float(np.max(h)),height_hold_rmse_m=float(np.sqrt(np.mean((alt-z)**2))),
        max_alignment_m=separation,clearance_m=float(np.min(truth['gap'])),max_odom_ms=1000*float(odom),
        max_cloud_ms=1000*float(cloud),last_odom_age_s=float(c[-1,-2]))
rule=dict(reached=bool(m['reason']=='goal'), clear=bool(details['clearance_m']>=.10),
          all_trees=bool(m['passed']==m['blockers']==8),gps=bool(v['gps_max_fix']==0 and len(v['external'])>=2),
          disarmed=bool(m['disarmed']),timestamps=bool(odom<=.16+1e-8 and cloud<=.35+1.e-8),
          takeoff=bool(separation<.005),horizontal=bool(xy<=.18),distance3d=bool(xyz<=.18),
          rms3d=bool(rms3<=.10),height=bool(details['height_hold_rmse_m']<=.10))
if '--strict' in sys.argv:
    # Recompute the upstream/downstream comparison at common timestamps.
    before=table('openvins_fc')
    idx=np.searchsorted(before[:,0]-800,u[:,0]-1.e-6)
    assert max(abs(before[idx,0]-800-u[:,0])) < 1.e-6
    actual=np.column_stack([np.interp(u[:,0],t,truth[name]) for name in ('x','y','z')])
    actual+=ref[0,1:4]-np.array([truth[name][ix] for name in ('x','y','z')])
    err0=np.linalg.norm(before[idx,1:3]-actual[:,:2],axis=1)
    err1=np.linalg.norm(u[:,1:3]-actual[:,:2],axis=1)
    assert np.max(abs(h-err1)) < 1.e-5
    assert abs(np.sqrt(np.mean(err0**2))-m['openvins_xy_rmse_m'])<.001
    assert abs(m['true_goal_3d_error_m']-xyz)<.002
    details.update(raw_xy_rmse_m=float(np.sqrt(np.mean(err0**2))),
                   end_raw_xy_m=float(err0[-1]),end_corrected_xy_m=float(err1[-1]),
                   depth_count=m['range_frames'],photo_count=m['flow_updates'])
    rule['assistance']=bool(m['odometry']=='assisted' and m['range_frames']>0 and m['flow_updates']>0)
    rule['arrival']=bool(np.linalg.norm(np.r_[c[-1,5:7]-np.loadtxt(p/'mission.txt')[3:5],
                            table('controls')[-1,1]-z])<.18)
    rule['body']=bool(np.isfinite(before).all() and np.isfinite(u).all())
details['exceeded']=[name for name,result in rule.items() if not result]
print('MEASUREMENT '+json.dumps(details,allow_nan=False))
(p/'measurement.json').write_text(json.dumps(details,indent=2,allow_nan=False))
if '--strict' in sys.argv and details['exceeded']:
    sys.exit('failed check(s): '+', '.join(details['exceeded']))
