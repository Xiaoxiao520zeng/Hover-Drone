"""Drop only the simulated depth producer after t=40 s in the negative control."""
from pathlib import Path
import json
import sys
import numpy as np

if sys.argv[1]=='inject':
    nav=Path('sim/forest100/nav.py')
    s=nav.read_text()
    key='cp.publish(info);dp.publish(z)'
    assert s.count(key)==1
    nav.write_text(s.replace(key,'cp.publish(info)\n        if t<40.:dp.publish(z)'))
    print('NEGATIVE CONTROL: depth publication stops at sensor time 40.000 s')
else:
    assert sys.argv[1]=='verify'
    p=Path(sys.argv[2])
    tr=np.genfromtxt(p/'truth.csv',names=True,dtype=None,encoding='utf8',delimiter=',')
    cmd=np.loadtxt(p/'commands.csv',delimiter=',',ndmin=2)
    end=tr['t'][tr['phase']=='track'][-1]-float((p/'time_origin.txt').read_text())
    m=json.loads((p/'metrics.json').read_text())
    check=json.loads((p/'verification.json').read_text())
    accepted=cmd[-1,0]
    assert int(sys.argv[3])==1
    assert m['reason']=='stale cloud' and m['disarmed'] and check['gps_max_fix']==0
    assert tr['armed'][-1]==0 and np.any(tr['phase']=='land')
    assert np.min(tr['gap'])>.1 and 39.90 <= accepted < end <=40.5
    assert 0.35-1e-8 <= end-(accepted-cmd[-1,-1]) <=.42 and np.max(cmd[:,-1])<=.3500001
    print('PROTECTION '+json.dumps(dict(stop_s=end,last_accepted_s=accepted,
        age_at_stop_s=end-accepted+cmd[-1,-1],last_valid_cloud_s=accepted-cmd[-1,-1],
        reason=m['reason'],disarmed=m['disarmed'],clearance=float(np.min(tr['gap'])))))
