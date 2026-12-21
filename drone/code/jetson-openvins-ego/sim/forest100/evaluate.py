"""只读本次飞行记录，比较同一时刻、同一飞控中心。未到达也保留数据。"""
import sys,csv,json
from pathlib import Path
import numpy as np
def rms(v):return float(np.sqrt(np.mean(v*v)))
def evaluate(p):
    log=(p/'run.log').read_text()
    profile=json.loads((p/'profile.json').read_text())
    check=json.loads((p/'verification.json').read_text())
    assert check['gps_max_fix']==0 and check['params']['GPS1_TYPE']==check['params']['GPS2_TYPE']==0
    assert check['params']['SIM_GPS_DISABLE']==check['params']['SIM_GPS2_DISABLE']==1
    def load(k):return np.loadtxt(p/(k+'.csv'),delimiter=',',ndmin=2)
    t0=float((p/'time_origin.txt').read_text())
    start,x0,y0,tx,ty,tz=np.loadtxt(p/'mission.txt')
    truth=np.genfromtxt(p/'truth.csv',names=True,dtype=None,encoding='utf8',delimiter=',')
    phase=truth['phase']=='track'
    t=truth['t']-t0
    end=t[phase][-1]
    ref=load('reference')
    f=load('fc')
    c=load('commands')
    assert np.all(np.diff(ref[:,0])>0) and np.all(np.diff(f[:,0])>0)
    # 净位移相对起飞前原点。比较绝对位置时保留坐标原点差，不做事后拟合。
    def pos(stamps):return np.column_stack([np.interp(stamps,ref[:,0],a) for a in ref[:,1:4].T])
    actual=pos(t[phase])-ref[0,1:4]
    active=f[(f[:,0]>=start)&(f[:,0]<=end)]
    ts=active[:,0]
    g=pos(ts)
    d=active[:,1:4]-g
    err=np.linalg.norm(d[:,:2],axis=1)
    raw=active[:,1:3]-[x0,y0]
    measured=g[:,:2]-ref[0,1:3]
    gap=truth['gap'][phase]
    w,x,y,z=[truth[k] for k in ('qw','qx','qy','qz')]
    yaw=np.unwrap(-np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    x,y,z,w=active[:,8:12].T
    a=np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))-np.interp(ts,t,yaw)
    wrap=lambda x:np.rad2deg(np.arctan2(np.sin(x),np.cos(x)))
    vx,vy=np.gradient(actual[:,:2],t[phase],axis=0).T
    moving=np.hypot(vx,vy)>=.08
    heading=abs(wrap(yaw[phase][moving]-np.arctan2(vy[moving],vx[moving])))
    reason=next((s[7:] for s in log.splitlines() if s.startswith('ending ')), 'aborted')
    if '树干包围盒相交' in log:reason='tree envelope overlap'
    results=dict(**profile,folder=p.name,reason=reason,disarmed=bool(truth['armed'][-1]==0),
        gps_fix=check['gps_max_fix'],track_s=end-start,truth_xyz_m=actual[-1].tolist(),
        max_truth_x_m=float(actual[:,0].max()),true_horizontal_path_m=np.linalg.norm(np.diff(actual[:,:2],axis=0),axis=1).sum(),
        true_goal_xy_error_m=float(np.linalg.norm(actual[-1,:2]-[100.,0.])),
        estimate_xy_m=raw[-1].tolist(),estimate_stamp_lag_s=float(end-ts[-1]),
        xy_rmse_m=rms(err),xy_p95_m=float(np.percentile(err,95)),xy_max_m=float(err.max()),
        x_rmse_m=rms(d[:,0]),y_rmse_m=rms(d[:,1]),z_rmse_m=rms(d[:,2]),yaw_rmse_deg=rms(wrap(a)),
        height_range_m=[actual[:,2].min(),actual[:,2].max()],height_rmse_m=rms(actual[:,2]-1.),
        min_tree_gap_m=gap.min(),closest_part=str(truth['part'][phase][gap.argmin()]),min_gap_x_m=actual[gap.argmin(),0],
        routes=len(load('routes')),moving_median_deg=float(np.median(heading)) if len(heading) else None,
        max_heading_deg=float(heading.max()) if len(heading) else None)
    if c.size:
        results.update(odom_age_p95_ms=np.percentile(c[:,-2],95)*1000,cloud_age_p95_ms=np.percentile(c[:,-1],95)*1000,
           feedback_rmse_m=rms(np.linalg.norm(c[:,5:8]-pos(c[:,0]),axis=1)),
           path_rmse_m=rms(np.linalg.norm(c[:,2:5]-pos(c[:,0]),axis=1)))
    for lim in (.5,1.):
        bad=np.flatnonzero(err>lim)
        results['first_over_%sm_at_x'%lim]=float(measured[bad[0],0]) if len(bad) else None
    with (p/'进度.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['阶段','导航秒','真值X米','真值Y米','估计X米','估计Y米','水平定位误差米','航向误差度'])
        for mark in list(range(10,101,10))+['结束']:
            ix=np.flatnonzero(measured[:,0]>=mark) if mark!='结束' else [len(ts)-1]
            if len(ix):
                j=ix[0]
                writer.writerow([mark,*np.round([ts[j]-start,*measured[j],*raw[j],err[j],wrap(a[j])],4)])
    # 另列几何上挡住初始直线的树。按机体实际通过该树前后 1.5 m 的时间段统计。
    trees=load('trees')
    blockers=trees[(abs(trees[:,1]-ref[0,2])<=trees[:,2])&(trees[:,0]>ref[0,1])&(trees[:,0]<ref[0,1]+100)]
    across=actual[:,0]+ref[0,1]
    passed=0
    with (p/'逐树净距.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['树干X米','树干Y米','树干宽度米','通过树干时机身横向偏移米','附近净距下界米','最近部件'])
        for x,y,r,z in blockers:
            k=np.flatnonzero(across>=x)
            if not len(k):continue
            near=np.flatnonzero(abs(across-x)<1.5)
            j=near[gap[near].argmin()]
            passed+=1
            writer.writerow([x,y,round(2*r,3),round(actual[k[0],1],4),round(gap[j],4),truth['part'][phase][j]])
    results.update(blockers=len(blockers),passed=passed)
    ctr=load('controls')
    readback=ctr[:,1] if ctr.size else None
    if ctr.size and (p/'height_feedback.csv').is_file():
        altitude=load('height_feedback')
        # 中止时，最后一次估计可能没有发出控制指令。
        altitude=altitude[np.searchsorted(altitude[:,0],ctr[:,0])]
        assert np.allclose(altitude[:,0],ctr[:,0]) and np.allclose(altitude[:,3],ctr[:,1])
        readback=altitude[:,1]
        results.update(control_height_rmse_m=rms(ctr[:,1]-(pos(ctr[:,0])[:,2]-ref[0,3])))
    if ctr.size:
        assert np.allclose(c[:,0],ctr[:,0]) and np.all(ctr[:,2]<=.60001)
        results.update(altitude_readback_m=[readback.min(),readback.max()],
             height_feedback_rmse_m=rms(readback-(pos(ctr[:,0])[:,2]-ref[0,3])))
    delivery=load('delivery')
    imu=delivery[delivery[:,0]==0]
    cam=delivery[delivery[:,0]==1]
    assert np.all(delivery[:,3]>=delivery[:,2]) and np.all(np.diff(imu[:,2])>0) and np.all(np.diff(cam[:,2])>0)
    with (p/'定位与高度.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['导航秒','实际前进米','实际高度米','飞控回报高度米','视觉高度米','定位X误差米','定位Y误差米','水平误差米','航向误差度'])
        # 高度统一相对于起飞前的本传感器参考点。以实际收到的飞控回报作保持，不外推。
        z0_est=f[:50,3].mean()
        ids=np.searchsorted(ctr[:,0],ts,side='right')-1
        alts=np.where(ids<0,np.nan,readback[ids])
        data=np.column_stack((ts-start,measured[:,0],g[:,2]-ref[0,3],alts,active[:,3]-z0_est,d[:,:2],err,wrap(a)))
        writer.writerows(np.round(data,6).tolist())
    # 离线归因对照：仅给真值每一步附加同刻的航向误差，原始轨迹和控制均不修正。
    dx,dy=np.diff(measured,axis=0).T
    mid=(a[1:]+a[:-1])/2.
    yy=np.cumsum(dx*np.sin(mid)+dy*(np.cos(mid)-1))
    results.update(yaw_only_end_y_m=float(yy[-1]),actual_relative_y_error_m=float(d[-1,1]-d[0,1]),
                   yaw_only_y_residual_rmse_m=rms(yy-(d[1:,1]-d[0,1])),yaw_end_deg=float(wrap(a[-1])))
    results.update(visual_height_end_m=active[-1,3]-z0_est,fc_height_end_m=readback[-1],control_height_end_m=ctr[-1,1])
    sensor=load('sensor')
    rr=(ref[:,0]>=start)&(ref[:,0]<=end)
    camera=json.loads((p/'geometry.json').read_text())['camera']
    results['camera']=camera
    results['sensor_vs_truth_max_m']=np.linalg.norm(sensor[rr,1:4]-ref[rr,1:4],axis=1).max()
    results['image_vs_truth_max_m']=results['sensor_vs_truth_max_m'] if camera=='matched' else 0.
    # 对照同架次的上游 OpenVINS 原始输出，使用相同飞控中心、相同采集时刻。
    # 原始估计没有闭环控制本次任务，所以这里只比较定位，不推测其实际落点。
    results['odometry']='openvins'
    if (p/'openvins_fc.csv').is_file():
        before=load('openvins_fc')
        before[:,0]-=800.  # 与 nav.sec 的仿真时钟原点相同
        k=np.searchsorted(before[:,0],ts-1.e-6)
        if np.any(k>=len(before)) or np.max(abs(before[k,0]-ts))>1.e-6:
            raise ValueError('原始和辅助里程计时刻不一致')
        upstream=before[k]
        e=upstream[:,1:4]-g
        x,y,z,w=upstream[:,4:8].T
        u=np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))-np.interp(ts,t,yaw)
        traces=load('registration')
        when=traces[:,0]-800.
        live=traces[(when>=start)&(when<=end)]
        results.update(odometry='assisted',openvins_xy_rmse_m=rms(np.linalg.norm(e[:,:2],axis=1)),
            openvins_z_rmse_m=rms(e[:,2]),openvins_yaw_rmse_deg=rms(wrap(u)),
            openvins_end_xy_error_m=float(np.linalg.norm(e[-1,:2])),
            range_frames=len(live),flow_updates=int(live[:,2].sum()))
    results.update(end_xy_error_m=float(err[-1]),position_rmse_m=rms(np.linalg.norm(d,axis=1)),
            true_goal_3d_error_m=float(np.linalg.norm(actual[-1]-[100.,0.,tz])))
    results.update(imu_hz=1/np.diff(imu[:,2]).mean(),cam_hz=1/np.diff(cam[:,2]).mean(),
            imu_median_delay_ms=np.median(imu[:,3]-imu[:,2])*1000)
    (p/'metrics.json').write_text(json.dumps(results,indent=2,ensure_ascii=False))
    print(json.dumps(results,ensure_ascii=False))
    return results,measured,raw,err,ts-start
if __name__=='__main__':
    for s in sys.argv[1:]:evaluate(Path(s))
