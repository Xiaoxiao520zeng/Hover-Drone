"""独立验收每轮，不以视觉定位本身充当真值。延迟和帧龄用仿真时钟。"""
from pathlib import Path
import json,csv,sys
import numpy as np
def read(p,name):
    return np.loadtxt(p/(name+'.csv'),delimiter=',',ndmin=2)
def info(p,name):
    return json.loads((p/(name+'.json')).read_text())
def rms(d):
    return float(np.sqrt(np.mean(np.sum(d*d,axis=1))))
def verify(p):
    profile=info(p,'profile')
    events=[json.loads(s) for s in (p/'events.jsonl').read_text().splitlines()]
    exits=[(e['name'],e['status']) for e in events if e['event']=='exit']
    v=info(p,'verification')
    assert v['params']['GPS1_TYPE']==v['params']['GPS2_TYPE']==v['gps_max_fix']==0
    assert v['params']['SIM_GPS_DISABLE']==v['params']['SIM_GPS2_DISABLE']==1 and len(v['external'])==2
    d=read(p,'delivery')
    imu,cam=d[d[:,0]==0],d[d[:,0]==1]
    for a in (imu,cam):
        assert np.all(np.diff(a[:,2])>0) and np.all(a[:,3]>=a[:,2]) and np.all(np.diff(a[:,3])>=0)
        assert np.all(np.diff(a[:,1])==1)
    assert np.all(np.diff(d[:,3])>=0)
    batch=profile['batch']
    assert np.allclose(np.ptp(imu[:,3].reshape(-1,batch),axis=1),0,atol=1.e-8)
    f=read(p,'fc')
    r=read(p,'reference')
    ex=read(p,'external')
    assert np.all(np.diff(f[:,0])>0) and np.all(np.diff(ex[:,1])>0)
    ix=np.searchsorted(f[:,0],ex[:,1])
    assert np.allclose(f[ix,0],ex[:,1]) and np.allclose(ex[:,2:5],f[ix,1:4]*[1,-1,-1])
    final=(p/'run.log').read_text()
    ok='result goal' in final and exits==[('flight',0),('launch',0),('master',0)]
    c=read(p,'commands')
    def at(t):
        return np.column_stack([np.interp(t,r[:,0],col) for col in r[:,1:4].T])
    q=dict(folder=p.name,**profile,ok=ok,imu_hz=1/np.mean(np.diff(imu[:,2])),
           imu_p50_ms=np.median(imu[:,3]-imu[:,2])*1000,imu_p95_ms=np.percentile(imu[:,3]-imu[:,2],95)*1000,
           stereo_hz=1/np.mean(np.diff(cam[:,2])),stereo_p50_ms=np.median(cam[:,3]-cam[:,2])*1000,
           fc_gap_max_ms=np.diff(f[:,0]).max()*1000,external_count=len(ex),
           odom_p50_ms=1000*np.median(c[:,-2]),cloud_p50_ms=1000*np.median(c[:,-1]),
           feedback_rmse_m=rms(c[:,5:8]-at(c[:,0])),
           older_80_count=int(np.sum(c[:,-2]>.08+1.e-12)),controller_count=len(c),
           odom_p95_ms=1000*np.percentile(c[:,-2],95))
    if ok:
        m=info(p,'metrics')
        assert m['end_armed']==0 and m['min_wall_gap_m']>0
        assert abs(rms(c[:,2:5]-at(c[:,0]))-m['flight_path_rmse_m'])<1e-7
        q.update(m)
        q['goal_signed_z_m']=m['final_fc_m'][2]-1.
    return q
if __name__=='__main__':
    rows=[verify(Path(s)) for s in sys.argv[1:]]
    for a in rows:
        print(a['folder'],a['ok'],*[round(a.get(k,-1)*scale,2) for k,scale in [('imu_hz',1),('imu_p50_ms',1),('odom_p50_ms',1),('tracking_rmse_m',100),('feedback_rmse_m',100),('flight_path_rmse_m',100),('goal_error_m',100),('min_wall_gap_m',100)]])
    Path('results.json').write_text(json.dumps(rows,indent=2)+'\n')
    keys=list(dict.fromkeys(k for r in rows for k in r))
    with open('results.csv','w',encoding='utf-8-sig') as stream:
        table=csv.DictWriter(stream,keys);table.writeheader();table.writerows(rows)
