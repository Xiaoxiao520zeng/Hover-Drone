"""只读使用仓库 SDF。平移、固定姿态，墙为世界坐标轴对齐的长方体。"""
from pathlib import Path
import numpy as np
from xml.etree import ElementTree as ET
root=Path(__file__).resolve().parent
model=root.parents[2]/'gazebo/models/hover_drone_no_arm/model.sdf'
link=ET.parse(model).find('model/link')
assert link.attrib['name']=='base_link'
def vector(s):return np.array([float(x) for x in s.split()])
bodies=link.findall('collision')
names=[x.attrib['name'] for x in bodies]
poses=np.array([vector(x.findtext('pose')) for x in bodies])
assert len(bodies)==30 and not poses[:,3:].any()
# SDF 没有独立 fc_center 坐标帧，仅在此实验中用飞控碰撞盒中心代替。
origin=poses[names.index('flight_controller'),:3]
xyz=poses[:,:3]-origin
box=np.array([x.find('geometry/box') is not None for x in bodies])
half=np.zeros_like(xyz)
for i,e in enumerate(bodies):
    if box[i]:half[i]=vector(e.findtext('geometry/box/size'))/2
    else:
        r=float(e.findtext('geometry/cylinder/radius'))
        half[i]=[r,r,float(e.findtext('geometry/cylinder/length'))/2]
assert len([n for n in names if n.startswith('sweep_')])==4
center=np.array([2.45,0.,1.])
wallhalf=np.array([.05,.75,2.85])
def gaps(fc):
    # 先求与墙在水平面内的精确距离，再与垂直间隔组合。桨盘按整圈扫掠计算。
    delta=np.abs(xyz+fc-center)-wallhalf
    a=np.maximum(delta-half,0.)
    gap=np.sqrt(np.sum(a*a,axis=1))
    radial=np.linalg.norm(np.maximum(delta[~box,:2],0.),axis=1)
    gap[~box]=np.hypot(np.maximum(radial-half[~box,0],0),a[~box,2])
    return gap
if __name__=='__main__':
    print('origin in base',origin,'min/extents',(xyz-half).min(0),(xyz+half).max(0))
    # 已知一条直行路线会由最前桨盘先碰墙，校验碰撞阈值及方向。
    x=2.4-(xyz+half)[:,0].max()
    for dx in (-.001,.001):
        ds=gaps([x+dx,0.,1.])
        assert abs(ds.min()-max(-dx,0))<1e-8 and names[ds.argmin()].startswith('sweep_front')
    print('1 mm before / after front contact: OK')
