"""Independent timestamp-aligned checks at takeoff. Never imported by the controller."""
from pathlib import Path
import csv,json,sys
import numpy as np
output=Path(sys.argv[1])
rows=json.loads((output/'review.json').read_text())
records=[]
for row in rows:
    p=output/row['case']
    def load(name):return np.loadtxt(p/(name+'.csv'),delimiter=',',ndmin=2)
    r,s,f=load('reference'),load('sensor'),load('fc')
    t=r[:,0]
    with (p/'truth.csv').open() as stream:
        truth=list(csv.DictReader(stream))[-len(t):]
    assert np.allclose(t,s[:,0])
    assert np.max(abs(np.array([float(v['t']) for v in truth])-t-(float(truth[-1]['t'])-t[-1])))<1.e-5
    z=np.array([float(v['z']) for v in truth])
    assert np.ptp(z-r[:,3])<1.e-5
    vz=np.array([float(v['vz']) for v in truth])
    climb=np.array([v['phase']=='climb' for v in truth])
    assert climb.any()
    k=np.where(climb)[0]
    up=(f[:,0]>=t[k[0]]) & (f[:,0]<=t[k[-1]])
    e=f[:,3]-np.interp(f[:,0],t,r[:,3])
    still=climb & (abs(z-z[0])<1.e-5)
    def peak(values):return float(np.max(abs(values)))
    def rms(values):return float(np.sqrt(np.mean(values**2)))
    trace=dict(case=p.name,source='original' if '-original-' in p.name else 'fixed',
               camera=row['camera'],screen_pass=row['screen_pass'],
               climb_separation_m=peak((s[:,3]-r[:,3])[climb]),
               climb_speed_disagreement_m_s=peak((vz-np.gradient(z,t))[climb]),
               stationary_vz_m_s=peak(vz[still]) if still.any() else None,
               climb_vio_z_peak_m=peak(e[up]),climb_vio_z_rmse_m=rms(e[up]),
               hover_rmse_m=row['hover_height_rmse_m'],tracking_z_rmse_m=row.get('tracking_z_rmse_m'),
               tracking_rmse_m=row.get('tracking_rmse_m'), goal_error_m=row.get('goal_error_m'))
    with (p/'climb.csv').open('w') as stream:
        w=csv.writer(stream)
        w.writerow(['time_s','physical_dz_m','integrated_dz_m','json_vz_m_s','physical_vz_m_s','vio_z_error_m'])
        w.writerows(zip(t[k],z[k]-z[0],s[k,3]-s[0,3],vz[k],np.gradient(z,t)[k],np.interp(t[k],f[:,0],e)))
    print('LIFTOFF '+json.dumps(trace))
    records.append(trace)
(output/'liftoff.json').write_text(json.dumps(records,indent=2))
original=[x for x in records if x['source']=='original']
fixed=[x for x in records if x['source']=='fixed']
assert len(original)==1 and len(fixed)==6
assert original[0]['climb_separation_m']>.05, 'did not reproduce baseline flight-model mismatch'
assert all(x['climb_separation_m']<.005 for x in fixed), 'takeoff separation exceeds 5 mm'
assert all(x['screen_pass'] for x in fixed), 'a corrected case failed the unchanged screen'
