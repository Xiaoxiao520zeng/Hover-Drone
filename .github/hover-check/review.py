"""Read-only check of saved trajectories. All frames are relative to the initial virtual IMU."""
import sys, csv, json
from pathlib import Path
import yaml
import numpy as np
from scipy.spatial.transform import Rotation

base = Path(__file__).resolve().parents[2]
root = base / 'drone/code/jetson-openvins-ego'
sys.path.insert(0, str(root/'sim/hover_sitl'))
import geometry as g
import audit
cfg = yaml.safe_load((root/'config/airframe_geometry.yaml').read_text())
rel = np.array(cfg['nominal_geometry']['imu_in_fc_m'])
lever = -((g.xyz-g.half).min(0)+(g.xyz+g.half).max(0))/2
origin = lever+rel
with (base/'01_网页与计算/R17/WholeDrone/02_尺寸/全部130组尺寸.csv').open(encoding='utf-8-sig') as f:
    parts = list(csv.reader(f))[1:]
assert len(parts) == 130
fc = next(row for row in parts if row[1]=='飞控')
fc_ref = (np.array(fc[5:8],float)+np.array(fc[8:11],float))/2
# Camera faces -Y in the assembly. FLU maps to -Y, +X, +Z in SketchUp.
R = np.array([[0,-1,0],[1,0,0],[0,0,1]])
centers,halves,names = [],[],[]
for row in parts:
    lo, hi = np.array(row[5:8],float), np.array(row[8:11],float)
    mid, half = (lo+hi)/2, (hi-lo)/2
    if row[1].startswith('桨叶'):
        # Replace each static blade with a conservative square around its swept disk.
        half[:2]=81.5
        mid[:2]=np.sign(mid[:2])*113.6
    centers.append(R@(mid-fc_ref)/1000)
    halves.append(abs(R)@half/1000)
    names.append(row[1])
centers, halves = np.array(centers), np.array(halves)
s = cfg['extents_m']
lower = -np.array([s['rear'],s['right'],s['down']])
upper = np.array([s['front'],s['left'],s['up']])
print('Nominal envelope m',upper-lower,'R17 reference hull m', (centers+halves).max(0)-(centers-halves).min(0))

def check(path):
    print('CASE',path.name,flush=True)
    log=(path/'run.log').read_text()
    iswall=path.name.startswith('wall')
    metadata=json.loads((path/'geometry.json').read_text())
    world_offset=np.array(metadata['fc_from_com_m']) + rel
    data={'case':path.name,'complete':('result goal' if iswall else 'result hover') in log}
    v=json.loads((path/'verification.json').read_text())
    data["hull_m"]=metadata["size_m"]
    data["camera"]=metadata["camera"]
    data['no_gps']=(v['gps_max_fix']==0 and v['params'].get('GPS1_TYPE')==v['params'].get('GPS2_TYPE')==0
        and v['params'].get('SIM_GPS_DISABLE')==v['params'].get('SIM_GPS2_DISABLE')==1 and bool(v['external']))
    if (path/'metrics.json').is_file(): data.update(json.loads((path/'metrics.json').read_text()))
    if data['complete'] and iswall:
        try:
            data.update(audit.verify(path))
        except Exception as e:
            data.update(ok=False, audit_error=repr(e))
    rows=list(csv.DictReader((path/'truth.csv').open()))
    rows=[r for r in rows if r['phase'] in ('hover','track','land','climb')]
    if rows:
        pos=np.array([[float(r[k]) for k in ('x','y','z')] for r in rows])-world_offset
        quat=np.array([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in rows])
        rot=Rotation.from_quat(quat)
        B=rot.as_matrix() if hasattr(rot,'as_matrix') else rot.as_dcm()
        flip=np.array([1.,-1.,-1.])
        B=B*flip[None,:,None]*flip[None,None,:]
        def gap(c,h):
            center=pos[:,None,:]+np.einsum('ijk,mk->imj', B,c)
            ext=np.einsum('ijk,mk->imj', abs(B),h)
            return np.linalg.norm(np.maximum(abs(center-g.center)-g.wallhalf-ext,0),axis=2)
        actual = gap(((upper+lower)/2)[None,:],((upper-lower)/2)[None,:])[:,0]
        ref = gap(centers,halves)
        data['nominal_box_gap_m']=float(actual.min())
        data['r17_replay_gap_m']=float(ref.min())
        data['r17_closest']=names[ref.min(axis=0).argmin()]
        data['sdf_all_flight_gap_m']=min(float(row['gap']) for row in rows)
    reasons=[]
    for k,test in [
        ('complete',data['complete']),('no GPS',data['no_gps']),('disarm',data.get('end_armed')==0),
        ('hover',data.get('hover_height_rmse_m',1)<=.10)]:
        if not test:reasons.append(k)
    if iswall:
        for k,test in [
            ('audit',data.get('ok',False)),('VIO',data.get('tracking_rmse_m',1)<=.10),
            ('goal',data.get('goal_error_m',1)<=.18),('clearance',min(data.get('nominal_box_gap_m',0),data.get('sdf_all_flight_gap_m',0))>=.10),
            ('freshness',data.get('max_odom_age_s',1)<=.16 and data.get('max_cloud_age_s',1)<=.35)]:
            if not test:reasons.append(k)
    data['screen_pass']=not reasons
    data['failed_checks']=reasons
    return data

if __name__=='__main__':
    import traceback
    out=Path(sys.argv[1])
    result=[]
    for path in sorted(out.glob('*')):
        if not path.is_dir():continue
        try:
            d=check(path)
        except Exception as e:
            traceback.print_exc()
            d=dict(case=path.name,screen_pass=False,error=repr(e))
        print('STATS '+json.dumps(d,ensure_ascii=False),flush=True)
        result.append(d)
    (out/'review.json').write_text(json.dumps(result,indent=2,ensure_ascii=False))
    print('SCREEN',sum(d['screen_pass'] for d in result),'/',len(result))
