"""Run the repository's R17 contact search on the exported triangle meshes.
Keep the multiple upload directories intact, assembling symlinks in a temporary folder only.
"""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import json
from concurrent.futures import ThreadPoolExecutor

root = Path("01_网页与计算").resolve()
script = root / '03_网页与计算/R17/work/space-reference.js'
cyl = root / 'R17/work/branch50.bin'
rig = root / '02_网页与计算/R17/work/rig17.bin'
with TemporaryDirectory() as temp:
    work = Path(temp)/"work"
    work.mkdir()
    for file in (cyl,rig):
        (work/file.name).symlink_to(file)
    def replay(case):
        slope,yaw,offset=case
        cmd = ['node',str(script),str(slope),'50','0','0',str(yaw),str(offset),'2','17']
        result = json.loads(subprocess.check_output(cmd,cwd=temp,timeout=460))
        steps = result['path']
        margin = steps[-1][3]
        print("R17",json.dumps(dict(slope=slope,yaw=yaw,offset=offset,start_margin_mm=steps[0][3],
            final_margin_mm=margin,tilt_deg=steps[-1][1],yaw_deg=steps[-1][0],
            angle_left_deg=result['stop'], step_count=len(steps),
            reaches_at_assumed_mm={str(l):margin>=l for l in [0,.1,.2,.3,.5]})),flush=True)
        if slope==yaw==offset==0:
            assert steps[0][3]<0 and margin>0
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(replay,[(12,25,0),(-12,-25,0),(24,45,12),(0,0,0),(0,0,-6),(0,0,6),(0,0,-12),(0,0,12)]))
with (root/'02_网页与计算/R17/Simulation/CaptureSpace50-Dense.csv').open(encoding='utf-8-sig') as f:
    rows=list(csv.reader(f))[1:]
    assert len(rows)==12025
    for travel in [0,.1,.2,.3,.5,1.]:
        n=sum(1 for row in rows if row[10] and row[18] and min(float(row[10]),float(row[18]))>=travel and float(row[5])==float(row[13])==0.)
        print('BOTH grid searches: geometric enclosure plus pad margin >=',travel,'mm:',n,'of',len(rows))
print('Equal-weight sampling grid, not a success probability. Geometric margin is a proxy only.')
