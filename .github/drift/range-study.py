"""Replay the existing right depth topic without changing range, FOV, cadence, quantization or mission."""
from pathlib import Path
import sys,hashlib,json,ast
import numpy as np
import yaml
import cv2
cv2.setNumThreads(1)
from scipy.spatial.transform import Rotation,Slerp
from align import Registration
folder = Path('sim/forest100')
C = np.array([[0,0,1],[-1,0,0],[0,-1,0]])
arm = np.array([.10525,-.0375,-.00315])
intr = [400.,400.,319.5,199.5]

def generate(p):
    # Use the actual V2 depth generator, no smoothing or downsampling besides the original step.
    geo=yaml.safe_load(Path('config/airframe_geometry.yaml').read_text())['nominal_geometry']
    F=np.array(geo['rotation_fc_from_imu'],float)
    offset=np.array(geo['imu_in_fc_m'])
    rig=yaml.safe_load(''.join(Path('config/openvins/kalibr_imucam_chain.yaml').read_text().splitlines(True)[1:]))
    cams=[np.array(rig['cam%d'%i]['T_imu_cam']) for i in (0,1)]
    fx,fy,cx,cy=rig['cam1']['intrinsics']
    assert np.allclose(F@cams[1][:3,3]+offset,arm) and np.allclose(F@cams[1][:3,:3],C)
    K=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
    ys,xs=np.mgrid[0:400:8,0:640:8]
    env=dict(cv2=cv2,K=K,ys=ys,xs=xs,cams=cams,np=np)
    code=ast.parse((folder/'nav.py').read_text())
    code.body=[node for node in code.body if (isinstance(node,ast.FunctionDef) and node.name in ['depth','forest_layout','texture','warp','render']) or
               (isinstance(node,ast.Assign) and isinstance(node.targets[0],ast.Name) and node.targets[0].id in ('ground','trees','tex'))]
    exec(compile(code,'V2 depth','exec'),env)
    assert np.array_equal(env['trees'],np.loadtxt(p/'trees.csv',delimiter=','))
    g=json.loads((p/'geometry.json').read_text())
    src='reference' if g['camera']=='raw' else 'sensor'
    ref=np.loadtxt(p/(src+'.csv'),delimiter=',')
    tr=np.genfromtxt(p/'truth.csv',names=True,encoding='utf8',dtype=None,delimiter=',')[-len(ref):]
    q=np.column_stack([tr[k] for k in ('qx','qy','qz','qw')])*[1,-1,-1,1]
    assert np.allclose(tr['t']-float((p/'time_origin.txt').read_text()),ref[:,0])
    delivery=np.loadtxt(p/'delivery.csv',delimiter=',')
    exposure=delivery[(delivery[:,0]==1)&(delivery[:,1]%2==0),2:]
    images=[];photos=[]
    for ts,_ in exposure:
        k=round(100*ts)
        assert abs(ref[k,0]-ts)<1.e-6
        B=Rotation.from_quat(q[k]).as_matrix()
        env['WF']=B@F
        env['dr']=env['WF']@cams[0][:3,:3]@np.linalg.inv(K)@np.array([xs.ravel(),ys.ravel(),np.ones(xs.size)])
        env['R']=env['WF']@cams[0][:3,:3]
        env['rays']=env['R']@np.linalg.inv(K)
        photos.append(env['render'](ref[k,1:4]+B@offset,1))
        images.append(env['depth'](ref[k,1:4]+B@offset)[::8,::8].copy())
    # Synthesize the delivered OAK gyro using the same interpolation and random stream.
    ts=delivery[delivery[:,0]==0,2]
    profile=json.loads((p/'profile.json').read_text())
    eps=np.random.RandomState(profile['seed']).normal(0,[.022,.015,.0195,.00157,.00131,.00157],(len(ts),6))
    omega=np.column_stack([np.interp(ts,ref[:,0],tr[k]) for k in ('wx','wy','wz')])@F
    if profile['noise']:
        omega+=eps[:,3:]
    print('LEVEL',Rotation.from_quat(q[0]).as_euler('xyz',degrees=True).tolist())
    np.savez('input.npz',images=images,photos=photos,imu=np.c_[ts,omega],exposure=exposure,fc=np.loadtxt(p/'fc.csv',delimiter=','))
    print('DEPTH',len(images),hashlib.sha256(np.asarray(images).tobytes()).hexdigest())

def refine():
    # The inputs available here are depth, capture/delivery times and the uncorrected odometry.
    data=np.load('input.npz')
    f=data['fc']
    t=f[:,0]
    e=data['exposure']
    avail=np.maximum.accumulate(f[:,7])
    active=(e[:,0]>t[0])&(e[:,0]<t[-1])
    tv=e[active,0]
    rot=Slerp(t,Rotation.from_quat(f[:,8:12]))(tv).as_matrix()
    pos=np.column_stack([np.interp(tv,t,v) for v in f[:,1:4].T])
    effective=np.maximum(np.searchsorted(t,tv),np.searchsorted(avail,e[active,1]))
    settings=[["clean",0.1,1,0.05,1,1],["gap10",0.1,1,0.05,1,1],["gap30",0.1,1,0.05,1,1],["lost",0.1,1,0.05,1,1],["noise1mm",0.1,1,0.05,1,1],["noise5mm",0.1,1,0.05,1,1]]
    F = np.array([[0.,0.,-1.],[0.,-1.,0.],[-1.,0.,0.]])
    imu=data['imu']
    stamps=imu[:,0]
    w=imu[:,1:]@F.T
    inc=Rotation.from_rotvec(.5*(w[1:]+w[:-1])*np.diff(stamps)[:,None]).as_quat()
    path=[[0.,0.,0.,1.]]
    for l,m,n,s0 in inc:
        x,y,z,w0=path[-1]
        path.append([w0*l+x*s0+y*n-z*m,w0*m-x*n+y*s0+z*l,
                     w0*n+x*m-y*l+z*s0,w0*s0-x*l-y*m-z*n])
    imu_R=Slerp(stamps,Rotation.from_quat(path)*Rotation.from_rotvec(.005*w))(np.clip(t,stamps[0],stamps[-1]))
    raw_R=Rotation.from_quat(f[:,8:12])
    diff=imu_R*raw_R.inv()
    delta_yaw=diff.as_euler('xyz')[:,2]
    yaw_R=Rotation.from_rotvec(np.c_[np.zeros((len(t),2)),delta_yaw])
    def rotate(corr):
        incs=np.diff(f[:,1:4],axis=0)
        corrected=.5*(corr[:-1].apply(incs)+corr[1:].apply(incs))
        return np.r_[f[:1,1:4],f[:1,1:4]+np.cumsum(corrected,axis=0)]
    p0=rotate(diff)
    base_angle=imu_R.as_euler('xyz')[:,2]-raw_R.as_euler('xyz')[:,2]
    rot=Slerp(t,imu_R)(tv).as_matrix()
    pos=np.column_stack([np.interp(tv,t,v) for v in p0.T])
    photos=data['photos'][active]
    for name,interval,wt,heading,hold,flow in settings:
        if interval==0:
            np.savez(name+'.npz',position=p0 if name=='gyro' else rotate(yaw_R),yaw=base_angle if name=='gyro' else delta_yaw,trace=[])
            continue
        engine=Registration(intr)
        rng=np.random.default_rng(340912)
        if not heading:
            engine.heading=lambda walls: 0.
        traj=p0.copy()
        yaw=base_angle.copy()
        prev=0
        for k,(stamp,img,p,B,index) in enumerate(zip(tv,data['images'][active],pos,rot,effective)):
            if index>=len(f):break
            traj[prev:index]=p0[prev:index]@engine.R.T+engine.b
            yaw[prev:index]+=np.arctan2(engine.R[1,0],engine.R[0,0])
            # Dropouts are confined to the localisation input in this offline test.
            gap={'gap10':10.,'gap30':30.,'lost':np.inf}.get(name,0.)
            if not 40. <= stamp < 40.+gap:
                sigma={'noise1mm':1.,'noise5mm':5.}.get(name,0.)
                z=img*.001
                if sigma:
                    z=np.where(img>0,np.rint(img+rng.normal(0,sigma,img.shape))*.001,0.)
                engine.add(stamp,p+B@arm,B@C,z,photos[k])
            prev=index
        traj[prev:]=p0[prev:]@engine.R.T+engine.b
        yaw[prev:]+=np.arctan2(engine.R[1,0],engine.R[0,0])
        np.savez(name+'.npz',position=traj,yaw=yaw,trace=engine.trace)
def measure(p):
    reads=lambda name: np.loadtxt(p/(name+'.csv'),delimiter=',')
    ref,f=reads('reference'),reads('fc')
    start,*_=np.loadtxt(p/'mission.txt')
    c=reads('commands')
    mask=(f[:,0]>=start)&(f[:,0]<=c[-1,0])
    t=f[mask,0]
    actual=np.column_stack([np.interp(t,ref[:,0],v) for v in ref[:,1:4].T])
    tr=np.genfromtxt(p/'truth.csv',names=True,encoding='utf8',dtype=None,delimiter=',')[-len(ref):]
    true_yaw=-np.unwrap(Rotation.from_quat(np.column_stack([tr[k] for k in ('qx','qy','qz','qw')])).as_euler('xyz')[:,2])
    base=np.unwrap(Rotation.from_quat(f[mask,8:12]).as_euler('xyz')[:,2])-np.interp(t,ref[:,0],true_yaw)
    for name in ["original","clean","gap10","gap30","lost","noise1mm","noise5mm"]:
        angle=base.copy()
        estimated=f[mask,1:4]
        used=0
        if name!='original':
            a=np.load(name+'.npz')
            estimated=a['position'][mask]
            angle+=a['yaw'][mask]
            used=int(a['trace'][:,2].sum()) if a['trace'].size else 0
        diff=estimated-actual
        rms=lambda x: float(np.sqrt(np.mean(x*x)))
        print('RANGE '+json.dumps(dict(method=name,used=used,xy=rms(np.linalg.norm(diff[:,:2],axis=1)),end=diff[-1].tolist(),
            z=rms(diff[:,2]),yaw=rms(np.degrees(np.arctan2(np.sin(angle),np.cos(angle)))))))
if __name__=='__main__':
    if sys.argv[1]=='generate':generate(Path(sys.argv[2]))
    if sys.argv[1]=='refine':refine()
    if sys.argv[1]=='measure':measure(Path(sys.argv[2]))
