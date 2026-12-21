"""Offline sensor consistency audit. No truth is fed to navigation."""
from pathlib import Path
import sys, json
import numpy as np
from scipy.spatial.transform import Rotation

def rms(x):
    return float(np.sqrt(np.mean(x*x)))

def at(t, src, x):
    return np.column_stack([np.interp(t, src, y) for y in x.T])

def wrap(a):
    return np.arctan2(np.sin(a),np.cos(a))

def check(p):
    f = np.genfromtxt(p/'truth.csv', names=True, dtype=None, encoding='utf8', delimiter=',')
    def table(k):
        return np.loadtxt(p/(k+'.csv'), delimiter=',')
    def meta(k):
        return json.loads((p/(k+'.json')).read_text())
    def cols(names):
        return np.column_stack([f[k] for k in names.split()])
    fc, feed, ref, sens = map(table, ['fc','delivery','reference','sensor'])
    epoch = float((p/'time_origin.txt').read_text())
    # Ignore simulator startup, before the first sensor frame and navigation epoch.
    f = f[f['t'] >= epoch - 1e-6]
    t = f['t']-epoch
    imu = feed[feed[:,0]==0][:,2]
    a = cols('ax ay az')
    w = cols('wx wy wz')
    q = cols('qx qy qz qw') * [1,-1,-1,1]
    rot = Rotation.from_quat(q)
    dt = np.diff(t)
    assert np.max(abs(dt-.01)) < 1e-6, (dt.min(),dt.max())
    mask = f['phase']=='track'
    assert mask.any()
    on = mask[1:] & mask[:-1]
    tilt = np.unwrap(rot.as_euler('xyz'),axis=0)
    target = (rot[:-1].inv()*rot[1:]).as_rotvec()/dt[:,None]
    # A causal ten-sample average represents angular motion over (t-dt,t].
    res = target - w[1:]
    trap = target - 0.5*(w[:-1]+w[1:])
    vel = cols('vx vy vz')
    acc = (rot[1:].apply(a[1:]) + rot[:-1].apply(a[1:]))*.5
    acc[:,2] -= 9.80665
    acc_res = acc - np.diff(vel,axis=0)/dt[:,None]
    k = np.argmin(abs(t))
    assert np.max(np.abs(t[k:]-ref[:,0]))<1e-6
    assert np.max(np.ptp(cols('x y z')[k:] - ref[:,1:4], axis=0)) < 1e-6
    F = np.array([[0,0,-1],[0,-1,0],[-1,0,0]])
    profile = meta('profile')
    noise = np.random.RandomState(profile['seed']).normal(0,[.022,.015,.0195,.00157,.00131,.00157],(len(imu),6))[:,3:]@F.T
    if not profile['noise']:
        noise.fill(0)
    live = fc[(fc[:,0]>=t[mask][0]) & (fc[:,0]<=t[mask][-1])]
    estimate = np.unwrap(Rotation.from_quat(live[:,8:12]).as_euler('xyz'),axis=0)
    theta = at(live[:,0],t,tilt)
    yaw_error = wrap(estimate[:,2]-theta[:,2])
    # Same increments, same coordinate origin, no rotation fitted to the path.
    x,y = at(live[:,0],t[k:],ref[:,1:3]).T
    ex,ey = live[:,1]-x,live[:,2]-y
    vxy = np.diff(live[:,1:3],axis=0)
    def remove(angle):
        b = -.5*(angle[:-1]+angle[1:])
        c,s = np.cos(b),np.sin(b)
        dx = vxy[:,0]*c - vxy[:,1]*s
        dy = vxy[:,0]*s + vxy[:,1]*c
        d = np.c_[np.cumsum(dx)-x[1:]+x[0],np.cumsum(dy)-y[1:]+y[0]]
        return [round(float(np.linalg.norm(d[-1])),5),round(rms(np.linalg.norm(d,axis=1)),5)]
    # Independent unaided inertial rotation from time zero. Comparison uses starting attitude only.
    def integrate(rates, stamps):
        delta = Rotation.from_rotvec(rates*np.diff(stamps)[:,None]).as_quat()
        q0 = np.array([0.,0.,0.,1.])
        path = [q0]
        for l,m,n,s in delta:
            x1,y1,z1,w1 = path[-1]
            path.append((w1*l+x1*s+y1*n-z1*m,w1*m-x1*n+y1*s+z1*l,
                         w1*n+x1*m-y1*l+z1*s,w1*s-x1*l-y1*m-z1*n))
        heading = np.unwrap(Rotation.from_quat(np.array(path)).as_euler('xyz')[:,2])
        err = wrap(np.interp(live[:,0],stamps,heading)-theta[:,2]+tilt[k,2])
        return [round(float(np.degrees(err[-1])),5),round(float(np.degrees(rms(err))),5),
                *remove(wrap(yaw_error-err))]
    fit = {}
    for tag,shift,add in [('raw',0,0),('centered',.005,0),('as_sent',0,noise),('centered_noisy',.005,noise)]:
        wi = at(imu+shift,t,w)+add
        fit[tag] = integrate(.5*(wi[1:]+wi[:-1]),imu)
    fit['interval_100Hz'] = integrate(w[k+1:],t[k:])
    print('SENSOR '+json.dumps(dict(camera=meta('geometry')['camera'],seed=profile['seed'],
        profile=profile['profile'],gyro_box_rad_s=rms(res[on]),gyro_endpoint_rad_s=rms(trap[on]),
        accel_box_m_s2=rms(acc_res[on]),sim_sep_xyz_m=np.abs((ref[:,1:4]-sens[:,1:4])[mask[k:]]).max(0).tolist(),
        vio_yaw_end_deg=float(np.degrees(yaw_error[-1])),vio_yaw_rms_deg=float(np.degrees(rms(yaw_error))),
        initial_yaw_deg=float(np.degrees(yaw_error[0])),gyro_variants=fit,
        xy_drift_m=[float(ex[-1]-ex[0]),float(ey[-1]-ey[0])],
        yaw_oracle_offline_xy_m=remove(yaw_error))))
if __name__=='__main__':
    assert len(sys.argv)==6
    for p in sys.argv[1:]:
        check(Path(p))
