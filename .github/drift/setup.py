"""Test changes are restricted to the runner's extracted copy of the candidate."""
from pathlib import Path
import os, re
name = os.environ['CASE']
opts = name.split('-')
folder = Path('sim/forest100')
def replace(file,key,new):
    p = Path(file)
    s = p.read_text()
    assert s.count(key)==1, key
    p.write_text(s.replace(key,new))
def param(file,key,value):
    p = Path(file)
    old = p.read_text()
    new,n = re.subn(r'(?m)^(\s*'+key+r':) [^\n]+',lambda m:m[1]+' '+str(value),old)
    assert n==1, key
    p.write_text(new)
def ros(key,value,kind="double"):
    p='launch/openvins_oak.launch'
    replace(p,'</node>',f'  <param name="{key}" value="{value}" type="{kind}"/>\n  </node>')
ros('save_total_state','true','bool')
ros('filepath_est','/tmp/state_estimate.txt','string')
ros('filepath_std','/tmp/state_std.txt','string')
if 'sync' in opts:
    ros('cam0_timeshift_cam_imu',0.005)
if 'sync6' in opts:
    ros('cam0_timeshift_cam_imu',0.006)
imu='config/openvins/kalibr_imu_chain.yaml'
cfg='config/openvins/estimator_config.yaml'
if 'gyro' in opts or 'imu' in opts:
    param(imu,'gyroscope_noise_density','0.00018')
    param(imu,'gyroscope_random_walk','0.000001')
if 'imu' in opts:
    param(imu,'accelerometer_noise_density','0.0025')
    param(imu,'accelerometer_random_walk','0.00001')
if 'walk' in opts:
    param(imu,'gyroscope_random_walk','0.000001')
if 'white' in opts:
    param(imu,'gyroscope_noise_density','0.00018')
if 'alias' in opts:
    replace(folder/'nav.py','    return a\ndef depth','    return cv2.GaussianBlur(a,(5,5),1.)\ndef depth')
print('APPLIED',name)
