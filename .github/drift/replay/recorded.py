"""Off-line replay of archived outputs. No simulator, estimator or vehicle connection."""
from pathlib import Path
import ast
import base64
import io
import hashlib
import json
from xml.etree import ElementTree as ET
from scipy.spatial.transform import Rotation, Slerp
import cv2
import numpy as np
from PIL import Image
import yaml

cv2.setNumThreads(1)
BASE=Path('candidate/drone/code')
RIG=BASE/'jetson-openvins-ego'
ASSET=BASE/'gazebo/models/hover_drone_no_arm'
OUT=Path('out')
REC,=Path('record').glob('forest-*')
REF='2fddd0deec8c012df4d3ef2f6405633a596b5a8b'
def table(key):
    return np.loadtxt(REC/(key+'.csv'),delimiter=',',ndmin=2)
def read(key):
    return json.loads((REC/(key+'.json')).read_text())
def vec(s):
    return np.fromstring(s,sep=' ')
def preview(img,tag='PREVIEW',width=1060):
    img=img.copy()
    if img.width>width:
        img.thumbnail((width,width*2),Image.Resampling.LANCZOS)
    buf=io.BytesIO()
    img.convert('RGB').save(buf,format='JPEG',quality=88)
    report(tag,buf.getvalue())
def report(tag,b):
    s=base64.b64encode(b).decode('ascii')
    print('SIZE',tag,len(s))
    for i in range(0,len(s),12000):
        print('B64',tag,i,s[i:i+12000])

def dae(file):
    d=ET.fromstring(file.read_text())
    for el in d.iter():
        el.tag=el.tag.split('}')[-1]
    assert d.findtext('asset/up_axis')=='Z_UP' and float(d.find('asset/unit').get('meter'))==1
    mats={item.get('id'):vec(item.findtext('.//diffuse/color'))[:3] for item in d.findall('library_effects/effect')}
    idx={item.get('id'):mats[item.find('instance_effect').get('url')[1:]] for item in d.findall('library_materials/material')}
    surfaces={item.get('symbol'):idx[item.get('target')[1:]] for item in d.findall('.//instance_material')}
    assert not any(d.findall('.//node/'+k) for k in ['matrix','translate','scale','rotate'])
    parts=[]
    for mesh in d.findall('library_geometries/geometry/mesh'):
        arrays={s.get('id'):vec(s.findtext('float_array')).reshape(-1,3) for s in mesh.findall('source')}
        vert={e.get('id'):arrays[e.find('input').get('source')[1:]] for e in mesh.findall('vertices')}
        for tris in mesh.findall('triangles'):
            mat=surfaces[tris.get('material')]
            ii={i.get('semantic'):(int(i.get('offset')),i.get('source')[1:]) for i in tris.findall('input')}
            indices=np.fromstring(tris.findtext('p'),sep=' ',dtype=np.int32).reshape(-1,len(ii))
            assert len(indices)==int(tris.get('count'))*3
            oi,pi=ii['VERTEX']
            on,pn=ii['NORMAL']
            positions=vert[pi][indices[:,oi]]
            normals=arrays[pn][indices[:,on]]
            parts.append(np.c_[positions,normals,np.tile(mat,(len(positions),1))])
    return np.ascontiguousarray(np.vstack(parts),np.float32)

def load_model():
    link=ET.parse(ASSET/'model.sdf').find('model/link')
    fc=vec(link.findtext("collision[@name='flight_controller']/pose"))[:3]
    meshes,instances={},[]
    for v in link.findall('visual'):
        pose=vec(v.findtext('pose'))
        name=v.findtext('geometry/mesh/uri').split('/')[-1]
        if name not in meshes:
            meshes[name]=dae(ASSET/'meshes'/name)
        instances.append((v.get('name'),name,pose))
    assert len(instances)==7 and len(meshes)==5 and len(link.findall('collision'))==30
    pts=np.concatenate([meshes[name][:,:3]@Rotation.from_euler('xyz',pose[3:]).as_matrix().T+pose[:3] for _,name,pose in instances])
    print('MESH',json.dumps(dict(parts={k:len(v)//3 for k,v in meshes.items()},triangles=len(pts)//3,
          bbox_mm=(np.ptp(pts,axis=0)*1000).round(4).tolist(),low=pts.min(0).tolist(),
          high=pts.max(0).tolist(),fc=fc.tolist(),wheelbase_mm=round(2*np.linalg.norm(instances[-1][2][:2])*1000,4))))
    assert np.allclose(np.ptp(pts,axis=0),[.3235,.3323,.1874],atol=.001)
    return fc,meshes,instances

def sensor():
    # Run the repository's published renderer at capture time. The display renderer
    # below never modifies these frames or the measurements used by the flight.
    code=ast.parse((RIG/'sim/forest100/nav.py').read_text())
    code.body=[node for node in code.body if (isinstance(node,ast.FunctionDef) and node.name in ['texture','warp','render','forest_layout','depth']) or
               (isinstance(node,ast.Assign) and isinstance(node.targets[0],ast.Name) and node.targets[0].id in ('ground','trees','tex'))]
    geo=yaml.safe_load((RIG/'config/airframe_geometry.yaml').read_text())['nominal_geometry']
    F=np.array(geo['rotation_fc_from_imu'],float)
    offset=np.array(geo['imu_in_fc_m'])
    rig=yaml.safe_load(''.join((RIG/'config/openvins/kalibr_imucam_chain.yaml').read_text().splitlines(True)[1:]))
    cams=[np.array(rig['cam%d'%i]['T_imu_cam']) for i in (0,1)]
    fx,fy,cx,cy=rig['cam1']['intrinsics']
    K=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
    ys,xs=np.mgrid[0:400:8,0:640:8]
    env=dict(ys=ys,xs=xs,cams=cams,np=np,K=K,cv2=cv2)
    exec(compile(code,'forest100/nav.py','exec'),env)
    assert np.allclose(table('trees'),env['trees'])
    return env,F,offset

class Mission:
    def __init__(self):
        for line in (REC/'source.sha256').read_text().splitlines():
            digest,key=line.split()
            assert key.startswith('sim/forest100/') and '..' not in key
            assert hashlib.sha256((RIG/key).read_bytes()).hexdigest()==digest
        self.metrics=read('metrics')
        m=self.metrics
        assert m['camera']=='raw' and m['profile']=='batch2' and m['seed']==23 and m['passed']==8
        assert not read('measurement')['exceeded']
        self.env,self.F,self.offset=sensor()
        self.trees=self.env['trees']
        self.ground=self.env['ground']
        f=np.genfromtxt(REC/'truth.csv',names=True,encoding='utf8',dtype=None,delimiter=',')
        self.ref=ref=table('reference')
        f=f[-len(ref):]
        t=f['t']-float((REC/'time_origin.txt').read_text())
        assert np.max(abs(ref[:,0]-t))<1.e-6 and np.max(abs(np.diff(t)-.01))<1.e-6
        assert np.max(np.ptp(np.column_stack([f[k] for k in ('x','y','z')])-ref[:,1:],axis=0))<1.e-6
        self.t=ref[:,0]
        self.p=ref[:,1:]
        self.q=np.column_stack([f[k] for k in ('qx','qy','qz','qw')])*[1,-1,-1,1]
        self.B=Rotation.from_quat(self.q).as_matrix()
        self.gap=f['gap']
        self.slerp=Slerp(self.t,Rotation.from_quat(self.q))
        self.idx=np.flatnonzero(f['phase']=='track')
        self.start,self.end=self.t[self.idx[[0,-1]]]
        j=self.idx[np.argmin(self.gap[self.idx])]
        self.closest=self.t[j]
        self.blocks=self.trees[(abs(self.trees[:,1]-self.p[0,1])<=self.trees[:,2])&(self.trees[:,0]>self.p[0,0])&(self.trees[:,0]<100.+self.p[0,0])]
        self.blocks=self.blocks[self.blocks[:,0].argsort()]
        assert len(self.blocks)==m['passed'] and abs(self.gap[j]-.4301422168418549)<1.e-5
        assert abs(self.end-self.start-m['track_s'])<.02
        self.pass_times=self.t[np.searchsorted(np.maximum.accumulate(self.p[:,0]),self.blocks[:,0])]
        self.goal=self.p[0]+[100,0,1]
        self.fc=table('fc')
        self.ov=table('openvins_fc')
        self.ov[:,0]-=800
        delivery=table('delivery')
        self.exposures=delivery[delivery[:,0]==1,2]
        print('FLIGHT',json.dumps(dict(folder=str(REC),start=self.start,end=self.end,closest=self.closest,part=f['part'][j],min_gap=self.gap[j],fc_at_start=self.p[0].tolist(),ground=self.ground,obstacles=self.blocks.round(4).tolist(),crossings=self.pass_times.tolist(),end_error=m['true_goal_xy_error_m'],track=m['track_s'],nav_points=len(self.idx))))
        print('NEAR',[(float(round(self.t[k],2)),self.p[k].round(3).tolist(),np.round(self.gap[k],3).item(),np.degrees(np.arctan2(self.B[k,1,0],self.B[k,0,0])).round(1).item()) for k in range(j-420,j+500,50)])
    def pose(self,t):
        k=min(len(self.t)-2,max(0,int(np.floor(t*100))))
        a=np.clip((t-self.t[k])*100.,0,1)
        return self.p[k]+a*(self.p[k+1]-self.p[k]),self.slerp(t).as_matrix()
    def view(self,t,eye=0):
        k=int(round(100*self.exposures[np.searchsorted(self.exposures,t+1.e-8,side='right')-1]))
        e=self.env
        B=self.B[k]
        e['WF']=B@self.F
        e['R']=e['WF']@e['cams'][0][:3,:3]
        e['rays']=e['R']@np.linalg.inv(e['K'])
        return e['render'](self.p[k]+B@self.offset,eye)

if __name__=='__main__':
    import moderngl
    ctx=moderngl.create_standalone_context(backend='egl',require=330)
    print('GL',ctx.info['GL_RENDERER'])
    fc,meshes,instances=load_model()
    m=Mission()
    frames=[m.view(m.closest+x) for x in (-3.,-1.5,-.8,0.)]
    pic=Image.fromarray(np.vstack([np.hstack(frames[:2]),np.hstack(frames[2:])]))
    pic.save(OUT/'camera.png')
    preview(pic,'sensor',1200)
