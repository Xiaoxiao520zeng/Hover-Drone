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

if 'gravity' in opts:
    param(cfg,'gravity_mag',9.80665)
if 'dense' in opts:
    param(cfg,'num_pts',300)
    param(cfg,'min_px_dist',8)
    param(cfg,'max_msckf_in_update',70)
if 'long' in opts:
    param(cfg,'max_slam',25)
    param(cfg,'max_clones',15)
if 'photo' in opts:
    param(cfg,'histogram_method','NONE')
if 'precise' in opts:
    param(cfg,'up_msckf_sigma_px',0.5)
    param(cfg,'up_slam_sigma_px',0.5)
if 'conservative' in opts:
    param(cfg,'up_msckf_sigma_px',1.5)
    param(cfg,'up_slam_sigma_px',1.5)
if 'pixel' in opts:
    param(cfg,'up_msckf_sigma_px',0.7)
    param(cfg,'up_slam_sigma_px',0.7)
if 'slow' in opts:
    replace(folder/'fly.py',"'--speedup','5'", "'--speedup','1'")
if 'quiet' in opts:
    param(imu,'gyroscope_noise_density','0.0001')
    param(imu,'gyroscope_random_walk','0.0000001')
if 'fixed' in opts:
    param(imu,'accelerometer_noise_density','0.003')
    param(imu,'accelerometer_random_walk','0.000003')
if 'strict' in opts:
    param(cfg,'fi_max_baseline',40.0)
    param(cfg,'fi_max_cond_number',10000.0)
if 'gyroSigma' in opts:
    param(imu,'gyroscope_noise_density','0.0003')
    param(imu,'gyroscope_random_walk','0.000003')
if 'accel' in opts:
    param(imu,'accelerometer_noise_density','0.006')
    param(imu,'accelerometer_random_walk','0.0001')

if "prior" in opts:
    ros('init_static_calibrated_gyro_std',0.00001)
if "prior3" in opts:
    ros('init_static_calibrated_gyro_std',0.00003)
if "prior5" in opts:
    ros('init_static_calibrated_gyro_std',0.000005)

if 'static' in opts:
    # Synthetic generator draws white gyro noise but has no time-varying bias.
    ros('init_static_calibrated_gyro_std',0.000002)
    param(imu,'gyroscope_random_walk','0.0000001')
if 'balanced' in opts:
    # Preserve conservative interpolation margin compared to injected accel noise.
    param(imu,'accelerometer_noise_density','0.01')
    param(imu,'accelerometer_random_walk','0.00005')
if 'wide' in opts:
    param(cfg,'num_pts',450)
    param(cfg,'min_px_dist',8)
    param(cfg,'max_msckf_in_update',100)
    param(cfg,'max_slam',30)
    param(cfg,'max_slam_in_update',20)
if 'strong' in opts:
    param(cfg,'up_msckf_sigma_px',2.0)
    param(cfg,'up_slam_sigma_px',2.0)
if 'slowbias' in opts:
    param(imu,'accelerometer_random_walk','0.00001')
if 'light' in opts:
    param(cfg,'max_slam',0)
if 'none' in opts:
    param(cfg,'use_fej','false')

if "fb" in opts:
    ros("klt_fb_px",0.5)
if "epi" in opts:
    ros("klt_rectified_dy",0.6)
if "small" in opts:
    ros("klt_window",9,"int")
if "medium" in opts:
    ros("klt_window",11,"int")

if 'range' in opts:
    import shutil
    for file in ['align.py','observer.py','supervise.py','run.sh']:
        shutil.copyfile(Path(__file__).parent/'assist'/file,folder/file)
    replace(folder/'nav.py','return all(x.get_num_connections()>0 for x in needed)','return ip.get_num_connections()>=2 and dp.get_num_connections()>=2 and all(x.get_num_connections()>0 for x in needed)')
    if 'axis' in opts:
        replace(folder/'observer.py',"float(os.environ.get('LINES', '0'))","0.05")
    if 'lightaxis' in opts:
        replace(folder/'observer.py',"float(os.environ.get('LINES', '0'))","0.015")
    if 'hybrid' in opts:
        replace(folder/'observer.py',"float(os.environ.get('FLOW','1'))","15")
    if 'nophoto' in opts:
        replace(folder/'observer.py',"float(os.environ.get('FLOW','1'))","0")
