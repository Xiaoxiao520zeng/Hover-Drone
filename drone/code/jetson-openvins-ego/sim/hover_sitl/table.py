import json,csv
from pathlib import Path
import numpy as np
from sensor_model import PROFILES
data=json.loads(Path('results.json').read_text())
fields=[('imu_hz','IMU采样率 Hz',1),('imu_p50_ms','IMU传输中位 ms',1),('stereo_p50_ms','双目传输中位 ms',1),
        ('odom_p50_ms','定位帧龄中位 ms',1),('odom_p95_ms','定位帧龄P95 ms',1),
        ('tracking_xy_rmse_m','导航水平定位RMSE cm',100),('tracking_xy_p95_m','导航水平P95 cm',100),
        ('tracking_xy_max_m','导航水平最大误差 cm',100),('tracking_z_rmse_m','垂直定位RMSE cm',100),
        ('vio_yaw_rmse_deg','定位航向RMSE 度',1),('heading_median_deg','机头跟随中位 度',1),
        ('heading_p95_deg','机头跟随P95 度',1),('track_height_rmse_m','真值定高RMSE cm',100),
        ('msckf_retained_median','MSCKF更新保留点数中位',1),
        ('tracking_rmse_m','采集时刻定位误差 cm',100),('feedback_rmse_m','控制时刻反馈位置误差 cm',100),
        ('flight_path_rmse_m','轨迹跟随误差 cm',100),('goal_error_m','降落前目标偏差 cm',100),
        ('min_wall_gap_m','最近墙距 cm',100),('takeoff_z_peak_m','起飞高度误差峰值 cm',100),
        ('track_seconds','跟随时间 s',1),('older_80_count','帧龄超过80ms次数',1),('controller_count','控制次数',1)]
with open('对照明细.csv','w',encoding='utf-8-sig') as f:
    w=csv.writer(f)
    w.writerow(['传感器输入','种子','完成','控制模式']+[v for k,v,m in fields]+['结果子目录'])
    print([v for k,v,m in fields])
    for profile,tag in PROFILES.items():
        g=[]
        for d in data:
            if d['profile']!=profile:continue
            vals=[d.get(k,float('nan'))*m for k,v,m in fields]
            w.writerow([tag,d['seed'],'是' if d['ok'] else '否',d.get('control','legacy')]+[round(x,3) for x in vals]+[d['folder']])
            if d['ok']:g.append(vals)
        if g:print(tag,np.mean(g,axis=0).round(3),np.sum(g,axis=0)[-2:])
