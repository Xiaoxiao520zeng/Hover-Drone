"""Play one archived motion through the real ROS OpenVINS path, without any flight controller."""
from pathlib import Path
import hashlib,json,os,time
import numpy as np
from scipy.spatial.transform import Rotation
import nav

src = Path(os.environ['RECORD'])
out = nav.work
epoch = float((src/'time_origin.txt').read_text())
rows = np.genfromtxt(src/'truth.csv',names=True,delimiter=',',dtype=None,encoding='utf8')
r = rows[rows['t']>=epoch-1e-6]
t = np.round(r['t']-epoch,6)
assert np.max(abs(t-np.arange(len(t))*.01))<1.e-6
ref = np.loadtxt(src/'reference.csv',delimiter=',')
sensor = np.loadtxt(src/'sensor.csv',delimiter=',')
geom = json.loads((src/'geometry.json').read_text())
lever = np.array(geom['fc_from_com_m'])
def columns(names):
    return np.column_stack([r[k] for k in names.split()])
q = columns('qx qy qz qw')*[1,-1,-1,1]
rot = Rotation.from_quat(q)
B = rot.as_matrix() if hasattr(rot,'as_matrix') else rot.as_dcm()
att = np.unwrap(rot.as_euler('xyz'),axis=0)
position = columns('x y z')
acc,gyro = columns('ax ay az'),columns('wx wy wz')
assert np.allclose(position-lever-nav.offset,ref[:,1:4],rtol=0,atol=1e-6)
assert np.array_equal(nav.trees,np.loadtxt(src/'trees.csv',delimiter=','))
assert geom['camera']==os.environ['CAMERA_PATH']
image_hash = hashlib.sha256()
imu_hash = hashlib.sha256()
publish_image = nav.image_msg
def image(h, arr, mono=True):
    image_hash.update(arr.tobytes())
    return publish_image(h,arr,mono)
nav.image_msg = image
send_imu = nav.ip.publish
def publish(m):
    imu_hash.update(np.asarray([m.header.stamp.to_nsec()*1e-9,m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z,m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z],dtype='<f8').tobytes())
    send_imu(m)
class ImuSink:
    publish = staticmethod(publish)
nav.ip = ImuSink()
# The simulation generates input from recorded motion. Only stereo and IMU reach OpenVINS.
started = time.monotonic()
for k,stamp in enumerate(t):
    nav.sense(stamp,position[k],B[k],acc[k],gyro[k],lever,sensor[k,1:4]+lever+nav.offset)
    if k%5==0:
        if (out/'cancel').exists():
            raise RuntimeError('cancelled')
        deadline = time.monotonic()+3
        while nav.fc and stamp-nav.fc[-1][0]>.19 and time.monotonic()<deadline:
            time.sleep(.002)
        time.sleep(.001)
time.sleep(.7)
nav.save()
stream = np.loadtxt(out/'delivery.csv',delimiter=',')
assert np.allclose(stream,np.loadtxt(src/'delivery.csv',delimiter=','),rtol=0,atol=1e-8)
f = np.loadtxt(out/'fc.csv',delimiter=',')
track = r['phase']=='track'
f = f[(f[:,0]>=t[track][0]) & (f[:,0]<=t[track][-1])]
assert np.all(np.diff(f[:,0])>0) and t[track][-1]-f[-1,0] < .1
assert f[0,0]-t[track][0] < .1
p = np.column_stack([np.interp(f[:,0], t, v) for v in ref[:,1:4].T])
e = f[:,1:4]-p
angle = Rotation.from_quat(f[:,8:12]).as_euler('xyz')[:,2] - np.interp(f[:,0],t,att[:,2])
yaw = np.degrees(np.arctan2(np.sin(angle), np.cos(angle)))
err = np.linalg.norm(e[:,:2],axis=1)
def rms(v): return float(np.sqrt(np.mean(v*v)))
summary = dict(case=os.environ['CASE'], profile=os.environ['PROFILE'], seed=int(os.environ['SEED']),
               camera=os.environ['CAMERA_PATH'], source=src.name, elapsed=round(time.monotonic()-started,2),
               image_hash=image_hash.hexdigest(),imu_hash=imu_hash.hexdigest(),frames=len(nav.poses),
               count=len(f),max_gap_s=float(np.diff(f[:,0]).max()),end_xyz_m=e[-1].tolist(),
               end_xy_m=float(err[-1]),xy_rmse_m=rms(err),z_rmse_m=rms(e[:,2]),yaw_rmse_deg=rms(yaw),
               start_yaw_deg=float(yaw[0]),end_yaw_deg=float(yaw[-1]),median_features=float(np.median([x[1] for x in nav.features])) if nav.features else None)
print('REPLAY '+json.dumps(summary))
(out/'replay.json').write_text(json.dumps(summary,indent=2))
