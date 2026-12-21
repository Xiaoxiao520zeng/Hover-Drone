"""Read-only cross-check of release records. No ROS or estimator imports."""
from pathlib import Path
import csv, hashlib, json, sys
import numpy as np


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def inspect(folder, checkout):
    def table(name):
        return np.loadtxt(folder/(name+'.csv'),delimiter=',',ndmin=2)

    def load(name):
        return json.loads((folder/(name+'.json')).read_text())

    def yaw(x,y,z,w):
        return np.unwrap(np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))

    def wrap(a):
        return np.degrees(np.arctan2(np.sin(a),np.cos(a)))

    sources={}
    for line in (folder/'source.sha256').read_text().splitlines():
        digest,key=line.split()
        assert key.startswith('sim/forest100/') and '..' not in key
        assert hashlib.sha256((checkout/key).read_bytes()).hexdigest()==digest
        sources[key]=digest
    assert set(sources)=={str(p.relative_to(checkout)) for p in (checkout/'sim/forest100').iterdir()
                         if p.suffix in ('.py','.sh')}
    m=load('metrics')
    cm=load('measurement')
    assert not cm['exceeded'] and m['reason']=='goal' and m['odometry']=='assisted'
    assert (folder/'binary.sha256').read_text().split()[0]=='ef985b68659891ecd5b39ca6bb6fc6a3120c5df12d3fdb2c0ffbf5b6aff77c41'
    tr=np.genfromtxt(folder/'truth.csv',names=True,delimiter=',',dtype=None,encoding='utf8')
    t=tr['t']-float((folder/'time_origin.txt').read_text())
    body=tr['phase']=='track'
    boot=np.argmin(abs(t))
    assert abs(t[boot])<1.e-6 and not tr['armed'][boot] and not tr['armed'][-1]
    assert np.min(tr['gap'])>=.1 and load('verification')['gps_max_fix']==0
    X=np.column_stack([tr[k] for k in ('x','y','z')])
    X-=X[boot].copy()
    true_yaw=-yaw(tr['qx'],tr['qy'],tr['qz'],tr['qw'])
    # Rebuild physical arrival separately from the 55/100 second estimated hold.
    start,x0,y0,tx,ty,tz=np.loadtxt(folder/'mission.txt')
    assert np.allclose((tx-x0,ty-y0,tz),(100,0,1.),atol=1.e-6,rtol=0)
    cmd=table('commands')
    h=table('height_feedback')
    fb=table('controls')
    assert np.allclose(cmd[:,0],fb[:,0]) and np.allclose(h[:,0],cmd[:,0])
    assert np.allclose(h[:,3],fb[:,1])
    goal=np.linalg.norm(X[body][-1]-np.array([100.,0.,1.]))
    assert goal<=.18 and abs(goal-m['true_goal_3d_error_m'])<1.e-5
    assert max(cmd[:,-2])<=.1600001 and max(cmd[:,-1])<=.3500001
    assert np.all(np.diff(cmd[:,0])>.049) and np.max(np.diff(cmd[:,0]))<.051
    measured=np.column_stack((cmd[:,5:7]-[tx,ty],h[:,3]-tz))
    hold=cmd[:,0]>=cmd[-1,0]-.550001
    assert np.max(np.linalg.norm(measured[hold],axis=1))<.18 and hold.sum()>=12
    # Recover the static blockers from geometry and verify actual passage.
    trees=table('trees')
    reference=table('reference')
    o=reference[0,1:4]
    obstacles=trees[(abs(trees[:,1]-o[1])<=trees[:,2])&(trees[:,0]>o[0])&(trees[:,0]<o[0]+100)]
    assert len(obstacles)==8 and all(np.max(X[body,0])+o[0]>=x for x in obstacles[:,0])
    f=table('fc')
    u=f[(f[:,0]>=start)&(f[:,0]<=t[body][-1])]
    a=table('openvins_fc')
    k=np.searchsorted(a[:,0]-800,u[:,0]-1.e-6)
    v=a[k]
    assert np.max(abs(v[:,0]-800-u[:,0]))<1.e-6
    truth=np.column_stack([np.interp(u[:,0],t,s) for s in X.T])
    heading=np.interp(u[:,0],t,true_yaw)
    before=v[:,1:4]-o-truth
    after=u[:,1:4]-o-truth
    e0=np.linalg.norm(before[:,:2],axis=1)
    e1=np.linalg.norm(after[:,:2],axis=1)
    y0=wrap(yaw(*v[:,4:8].T)-heading)
    y1=wrap(yaw(*u[:,8:12].T)-heading)
    for value,key in [(rms(e0),'openvins_xy_rmse_m'),(rms(e1),'xy_rmse_m'),
                      (rms(y0),'openvins_yaw_rmse_deg'),(rms(y1),'yaw_rmse_deg'),
                      (rms(np.linalg.norm(after,axis=1)),'position_rmse_m')]:
        assert abs(value-m[key])<2.e-5,(key,value,m[key])
    # Attribute lateral drift to heading only as a diagnostic, never a correction.
    theta=np.radians((y0[:-1]+y0[1:])/2)
    dx,dy=np.diff(truth[:,:2],axis=0).T
    estimate=np.cumsum(np.sin(theta)*dx+(np.cos(theta)-1.)*dy)
    lateral=before[1:,1]-before[0,1]
    idx=np.r_[0,np.searchsorted(np.maximum.accumulate(truth[:,0]),np.arange(2,99,2)),-1]
    by_x=np.column_stack([truth[:,0],u[:,0]-start,e0,e1,y0,y1,before[:,2],after[:,2]])[idx]
    tag=f"{m['camera']}-{m['profile']}-{m['seed']}"
    result=dict(tag=tag,hold=int(hold.sum()),rms3d=m['position_rmse_m'],
        xye0=rms(e0),xye1=rms(e1),yaw0=rms(y0),yaw1=rms(y1),
        predicted_y_m=float(estimate[-1]),measured_y_m=float(lateral[-1]),
        lateral_residual_m=rms(estimate-lateral),goal3d=float(goal),
        terrain_clearance_m=float(np.min(tr['gap'])),n=len(u),data=by_x.round(6).tolist())
    print('CURVE '+json.dumps(result,allow_nan=False,separators=(',',':')))


if __name__=='__main__':
    files=sorted(Path('records').glob('flight-release-*/forest-*/metrics.json'))
    assert len(files)==int(sys.argv[1]),len(files)
    for f in files:
        inspect(f.parent,Path('candidate/drone/code/jetson-openvins-ego'))
    print('VERIFIED',len(files))
