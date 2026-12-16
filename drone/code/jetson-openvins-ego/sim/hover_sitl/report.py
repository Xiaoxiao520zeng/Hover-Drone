"""按同一采集时间、同一飞控中心做比较，不拟合对齐轨迹。"""
from pathlib import Path
import numpy as np
import csv,sys,json
path=Path(sys.argv[1])
log=(path/'run.log').read_text()
if 'result goal' not in log and 'result hover' not in log:
    raise SystemExit('该轮没有完成，保留原始记录，不输出到点统计。')
def read(tag):
    return np.loadtxt(path/(tag+'.csv'),delimiter=',',ndmin=2)
def rms(x):return float(np.sqrt(np.mean(x*x)))
with open(path/'truth.csv') as f:rows=list(csv.DictReader(f))
hover=[r for r in rows if r['phase']=='hover']
air=[r for r in rows if r['phase'] in ('hover','track')]
# 高度按起飞点算相对爬升，去除均匀重心到飞控的竖直距离，避免将安装高度计入误差。
z0=float(rows[0]['z'])
height=np.array([float(r['z'])-z0 for r in hover])
out=dict(hover_height_min_max_m=[height.min(),height.max()],
         hover_height_rmse_m=rms(height-1),end_armed=int(rows[-1]['armed']),
         final_alt_m=float(rows[-1]['z'])-z0,final_mode=int(rows[-1]['mode']),
         motor_end=[int(rows[-1]['m'+str(i)]) for i in range(1,5)])
if any(row['phase']=='track' for row in rows):
    r=read('reference');f=read('fc');c=read('commands')
    assert (np.diff(r[:,0])>0).all()
    f=f[(f[:,0]>=r[0,0])&(f[:,0]<=r[-1,0])]
    def at(t):return np.array([np.interp(t,r[:,0],col) for col in r[:,1:4].T]).T
    delta=f[:,1:4]-at(f[:,0])
    e=np.linalg.norm(delta,axis=1)
    # 以最后一条跟踪指令对应的真值评价到点误差，不能使用落地后的高度。
    vmax=float((path/"speed.txt").read_text()) if (path/"speed.txt").exists() else 1.
    out["max_speed_m_s"]=vmax
    finish=at(c[-1,0])
    tracking=(f[:,0]>=c[0,0])&(f[:,0]<=c[-1,0])
    out.update(tracking_rmse_m=rms(e[tracking]),tracking_max_m=e[tracking].max(),
               tracking_xy_rmse_m=rms(np.linalg.norm(delta[tracking,:2],axis=1)),
               tracking_z_rmse_m=rms(delta[tracking,2]),
               speed_ceiling_fraction=float(np.mean(np.linalg.norm(c[:,8:11],axis=1)>vmax-.0001)),
               track_seconds=c[-1,0]-c[0,0])
    # 不做刚体拟合或时间校正。所有误差以实际机体的飞控中心为基准。
    sensor=read("sensor")
    assert np.allclose(sensor[:,0],r[:,0]) and np.all(np.diff(f[:,0])>0)
    height_delta=delta[:,2]
    climb=(f[:,0]>=8.)&(f[:,0]<c[0,0])
    height_peak=np.where(climb,abs(height_delta),-1.).argmax()
    vi=np.column_stack([np.interp(c[:,0],f[:,0],v) for v in f[:,4:6].T])
    # 将指令由机头前右转换到世界水平面后，比较不同滞后值下的速度均方根差异。
    x,y,z,w=f[:,8:12].T
    h=np.interp(c[:,0],f[:,0],np.unwrap(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))))
    forward,right=c[:,8],c[:,9]
    vi_cmd=np.column_stack([forward*np.cos(h)+right*np.sin(h),forward*np.sin(h)-right*np.cos(h)])
    # 使用相同数量的样本。结果包括飞控和机身响应，不能解释为消息延迟。
    n=len(c)-17
    lag=np.array([rms(vi[i:i+n]-vi_cmd[:n]) for i in range(17)])
    out.update(takeoff_z_peak_m=float(abs(height_delta[height_peak])),
               takeoff_z_peak_s=float(f[height_peak,0]),
               sensor_z_separation_peak_m=float(abs(sensor[:,3]-r[:,3]).max()),
               sensor_z_separation_track_m=float(abs(np.interp(c[:,0],r[:,0],sensor[:,3]-r[:,3])).max()),
               estimated_velocity_lag_s=float(np.median(np.diff(c[:,0]))*np.argmin(lag)),
               flight_path_xy_rmse_m=rms(np.linalg.norm(c[:,2:4]-at(c[:,0])[:,:2],axis=1)),
               flight_path_peak_m=np.linalg.norm(c[:,2:5]-at(c[:,0]),axis=1).max())
    target=np.array([4.6,0.,1.])
    closest=min(air,key=lambda row:float(row['gap']))
    rates=np.array([[float(a[name]) for name in ['wx','wy','wz']] for a in air])
    out.update(odom_samples=len(f),odom_start_s=float(f[0,0]),odom_end_s=float(f[-1,0]),
        position_rmse_m=rms(e),axis_rmse_m=np.sqrt((delta**2).mean(axis=0)).tolist(),
        position_max_m=float(e.max()),position_p95_m=float(np.percentile(e,95)),
        route_count=len(read('routes')),velocity_commands=len(c),
        flight_path_rmse_m=rms(np.linalg.norm(c[:,2:5]-at(c[:,0]),axis=1)),
        final_fc_m=finish.tolist(),goal_error_m=float(np.linalg.norm(finish-target)),
        goal_xy_error_m=float(np.linalg.norm(finish[:2]-target[:2])),
        min_wall_gap_m=float(closest['gap']),closest_part=closest['part'],
        peak_gyro_rad_s=float(abs(rates).max()),rms_gyro_rad_s=rms(rates),
        max_odom_age_s=c[:,-2].max(),max_cloud_age_s=c[:,-1].max())
print(json.dumps(out,indent=2))
(path/'metrics.json').write_text(json.dumps(out,indent=2)+'\n')
