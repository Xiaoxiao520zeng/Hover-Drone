"""Replay the existing right depth topic without changing range, FOV, cadence, quantization or mission."""
from pathlib import Path
import sys,hashlib,json,ast
import numpy as np
import yaml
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
    env=dict(ys=ys,xs=xs,cams=cams,np=np)
    code=ast.parse((folder/'nav.py').read_text())
    code.body=[node for node in code.body if (isinstance(node,ast.FunctionDef) and node.name in ['depth','forest_layout']) or
               (isinstance(node,ast.Assign) and isinstance(node.targets[0],ast.Name) and node.targets[0].id in ('ground','trees'))]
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
    images=[]
    for ts,_ in exposure:
        k=round(100*ts)
        assert abs(ref[k,0]-ts)<1.e-6
        B=Rotation.from_quat(q[k]).as_matrix()
        env['WF']=B@F
        env['dr']=env['WF']@cams[0][:3,:3]@np.linalg.inv(K)@np.array([xs.ravel(),ys.ravel(),np.ones(xs.size)])
        images.append(env['depth'](ref[k,1:4]+B@offset)[::8,::8].copy())
    np.savez('input.npz',images=images,exposure=exposure,fc=np.loadtxt(p/'fc.csv',delimiter=','))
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
    for name,interval,wt,wr in [('full',.2,1,1),('short',.1,1,1),('sparse',.4,1,1),('heading',.2,1,1.e10)]:
        engine=Registration(intr,interval=interval,strength=wt,angular=wr)
        path=f[:,1:4].copy()
        yaw=np.zeros(len(path))
        prev=0
        for k,(stamp,img,p,B,index) in enumerate(zip(tv,data['images'][active],pos,rot,effective)):
            if index>=len(f):break
            path[prev:index]=path[prev:index]@engine.R.T+engine.b
            yaw[prev:index]=engine.angle
            engine.add(stamp,p+B@arm,B@C,img*.001)
            prev=index
        path[prev:]=path[prev:]@engine.R.T+engine.b
        yaw[prev:]=engine.angle
        np.savez(name+'.npz',position=path,yaw=yaw,trace=engine.trace)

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
    for name in ('original','full','short','sparse','heading'):
        angle=base.copy()
        estimated=f[mask,1:4]
        used=0
        if name!='original':
            a=np.load(name+'.npz')
            estimated=a['position'][mask]
            angle+=a['yaw'][mask]
            used=int(a['trace'][:,2].sum())
        diff=estimated-actual
        rms=lambda x: float(np.sqrt(np.mean(x*x)))
        print('RANGE '+json.dumps(dict(method=name,used=used,xy=rms(np.linalg.norm(diff[:,:2],axis=1)),end=diff[-1].tolist(),
            z=rms(diff[:,2]),yaw=rms(np.degrees(np.arctan2(np.sin(angle),np.cos(angle)))))))
if __name__=='__main__':
    if sys.argv[1]=='generate':generate(Path(sys.argv[2]))
    if sys.argv[1]=='refine':refine()
    if sys.argv[1]=='measure':measure(Path(sys.argv[2]))
