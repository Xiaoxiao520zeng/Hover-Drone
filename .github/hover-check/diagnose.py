"""Re-read the archived initial cloud experiments without feeding truth into the estimator."""
from pathlib import Path
import numpy as np
import json,csv,sys

for folder in sorted(Path(sys.argv[1]).glob('*/wall-batch2-23-*')):
    def data(name):
        return np.loadtxt(folder/(name+'.csv'),delimiter=',',ndmin=2)
    r,s,f,e,c = (data(k) for k in ('reference','sensor','fc','external','commands'))
    t=r[:,0]
    assert np.allclose(t,s[:,0])
    with (folder/'truth.csv').open() as stream:
        rows=list(csv.DictReader(stream))
    start=float(rows[-1]['t'])-t[-1]
    # Reconcile exact clock origin from the last sampled point and the returned physical height.
    truth=rows[-len(t):]
    z=np.array([float(row['z']) for row in truth])
    assert np.ptp(z-r[:,3])<1.e-5
    assert np.max(np.abs([float(row['t'])-start-tt for row,tt in zip(truth,t)]))<1.e-5
    vz=np.array([float(row['vz']) for row in truth])
    a=np.array([float(row['az'])-9.80665 for row in truth])
    dz=np.gradient(z,t)
    k=int(np.argmax(abs(s[:,3]-r[:,3])))
    err=f[:,3]-np.interp(f[:,0],t,r[:,3])
    print('RUN',str(folder),'peak difference',s[k,3]-r[k,3], 'peak at',t[k], 'clock origin',start)
    print('t | physical dz | integrated dz | physical speed | velocity field | specific force minus g | VIO error z')
    for i in range(k-35,k+81):
        if i%5==0 or abs(k-i)<5:
            print('Z',*[round(float(v),5) for v in [t[i],z[i]-z[0],s[i,3]-s[0,3],dz[i],vz[i],a[i],np.interp(t[i],f[:,0],err)]])
    print('velocity source RMS and peak separation from differentiated position',np.sqrt(np.mean((vz-dz)**2)),np.abs(vz-dz).max())
    print('external vertical velocity vs interpolated nav, sign adjusted',np.min(-e[:,7]),np.max(-e[:,7]))
