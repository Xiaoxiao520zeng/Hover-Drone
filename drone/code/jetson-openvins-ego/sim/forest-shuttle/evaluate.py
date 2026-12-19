"""离线评估同一架次的十段往返。先按传感器采集时刻对齐真值，不拟合轨迹、不重置原点。"""
import csv, json, os, sys
from pathlib import Path
import numpy as np

def rms(v):
    return float(np.sqrt(np.mean(np.square(v))))

def wrap(rad):
    return np.rad2deg(np.arctan2(np.sin(rad),np.cos(rad)))

def table(path,columns,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as out:
        w=csv.writer(out)
        w.writerow(columns)
        w.writerows(rows)

def main(p):
    def load(tag):
        return np.loadtxt(p/(tag+'.csv'),delimiter=',',ndmin=2)
    log=(p/'run.log').read_text(errors='replace')
    profile=json.loads((p/'profile.json').read_text())
    check=json.loads((p/'verification.json').read_text())
    params=check['params']
    assert check['gps_max_fix']==0 and params['GPS1_TYPE']==params['GPS2_TYPE']==0
    assert params['SIM_GPS_DISABLE']==params['SIM_GPS2_DISABLE']==1
    assert params['EK3_SRC1_POSXY']==6 and check['odometry']>0 and check['external']
    assert profile['batch']==2 and profile['seed']==23 and profile['noise']
    t0=float((p/'time_origin.txt').read_text())
    start,x0,y0,tx,ty,tz=np.loadtxt(p/'mission.txt')
    assert np.allclose([tx-x0,ty-y0,tz],[100,0,1])
    with (p/'legs.csv').open() as f:
        arrived=list(csv.DictReader(f))
    completed=len(arrived)
    assert completed<=10
    # truth.csv 最末一行也可能是提前终止的碰撞帧。直接使用该帧的时间和净距。
    keep=('t','phase','x','y','z','qw','qx','qy','qz','part','gap','armed')
    with (p/'truth.csv').open() as f:
        reader=csv.reader(f)
        header=next(reader)
        cols=[header.index(v) for v in keep]
        truth=np.array([tuple(row[i] for i in cols) for row in reader if len(row)==len(header)],
                       dtype=[(v,'U48' if v in ('part','phase') else 'f8') for v in keep])
    t=truth['t']-t0
    tr=truth['phase']=='track'
    assert tr.any() and np.all(np.diff(t)>0)
    ti=t[tr]
    end=ti[-1]
    ref=load('reference')
    f=load('fc')
    assert np.all(np.diff(f[:,0])>0) and np.all(np.diff(ref[:,0])>0)
    r0=ref[0,1:4]
    xyz=np.column_stack([truth[k] for k in ('x','y','z')])
    xyz-=xyz[np.abs(t).argmin()].copy()
    assert np.allclose(np.interp(ref[:,0],t,xyz[:,0]),ref[:,1]-r0[0],atol=.0001)
    actual=xyz[tr]
    def interp(stamps):
        return np.column_stack([np.interp(stamps,t,v) for v in xyz.T])
    active=f[(f[:,0]>=start)&(f[:,0]<=end)]
    ts=active[:,0]
    meas=interp(ts)
    raw=active[:,1:4]-np.r_[x0,y0,f[:50,3].mean()]
    # 与原版一致，位置 RMSE 用飞控中心的世界坐标；地面轨迹图各自减去起飞值。
    d=active[:,1:4]-meas-r0
    err=np.linalg.norm(d[:,:2],axis=1)
    w,x,y,z=[truth[k] for k in ('qw','qx','qy','qz')]
    yaw=np.unwrap(-np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    x,y,z,w=active[:,8:12].T
    yaw_error=wrap(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))-np.interp(ts,t,yaw))
    gap=truth['gap'][tr]
    part=truth['part'][tr]
    cum=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(actual[:,:2],axis=0),axis=1))]
    routes=load('routes')
    ctrl=load('controls')
    cmd=load('commands')
    assert np.allclose(cmd[:,0],ctrl[:,0]) and np.all(ctrl[:,2]<=.60001)
    delivery=load('delivery')
    imu=delivery[delivery[:,0]==0]; cam=delivery[delivery[:,0]==1]
    assert np.all(delivery[:,3]>=delivery[:,2]) and np.all(np.diff(imu[:,2])>0) and np.all(np.diff(cam[:,2])>0)
    reason=next((line[7:] for line in log.splitlines() if line.startswith('ending ')), 'aborted')
    if '树干包围盒相交' in log:reason='tree envelope overlap'
    finished=bool(completed==10 and reason=='goal' and truth['armed'][-1]==0 and 'result goal' in log)
    intervals=[]
    begin=start
    for i,row in enumerate(arrived):
        assert int(row['leg'])==i+1 and abs(float(row['start_s'])-begin)<1.e-5
        assert np.isclose(float(row['target_dx']),100 if i%2==0 else 0)
        finish=float(row['end_s'])
        assert begin<finish<=end+1.e-5
        intervals.append((begin,finish,True))
        begin=finish
    if completed<10 and end>begin+.0001:intervals.append((begin,end,False))
    assert intervals
    boundaries=[b for _,b,_ in intervals[:-1]]
    def which(stamps):
        return np.searchsorted(boundaries,np.round(stamps,6),side='left')+1
    truth_ids=which(ti)
    vio_ids=which(ts)
    data=[]
    progress=[]
    tree_rows=[]
    trees=load('trees')
    blockers=trees[(abs(trees[:,1]-r0[1])<=trees[:,2])&(trees[:,0]>r0[0])&(trees[:,0]<r0[0]+100)]
    assert len(trees)==176 and len(blockers)==8
    for i,(a,b,done) in enumerate(intervals):
        goal=100. if i%2==0 else 0.
        direction=1 if i%2==0 else -1
        mode='去程' if i%2==0 else '回程'
        inds=np.flatnonzero(truth_ids==i+1)
        if not len(inds):continue
        lo,hi=inds[0],inds[-1]
        prev=max(0,lo-1)
        ia=np.flatnonzero(vio_ids==i+1)
        ii=ia[-1] if len(ia) else np.searchsorted(ts,b,side='right')-1
        close=inds[gap[inds].argmin()]
        pos=actual[hi]
        passed=0
        for bx,by,half,top in blockers[::direction]:
            xx=actual[inds,0]+r0[0]
            k=np.flatnonzero((xx-bx)*direction>=0)
            if not len(k) or (xx[0]-bx)*direction>=0:continue
            near=inds[abs(xx-bx)<1.5]
            if not len(near):continue
            j=near[gap[near].argmin()]
            tree_rows.append([i+1,mode,bx,by,2*half,round(actual[inds[k[0]],1],5),round(gap[j],5),part[j]])
            passed+=1
        row=dict(leg=i+1,direction=mode,completed=done,start_s=a,end_s=b,duration_s=b-a,
                 target_x_m=goal,truth_xyz_m=pos.tolist(),estimate_xy_m=raw[ii,:2].tolist(),
                 position_lag_ms=(b-ts[ii])*1000,goal_error_m=float(np.hypot(pos[0]-goal,pos[1])),
                 path_m=float(cum[hi]-cum[prev]),total_path_m=float(cum[hi]),
                 xy_rmse_m=rms(err[ia]) if len(ia) else None,xy_last_error_m=float(err[ii]),
                 height_rmse_m=rms(actual[inds,2]-1),yaw_last_deg=float(yaw_error[ii]),
                 min_gap_m=float(gap[close]),closest=str(part[close]),min_gap_x_m=float(actual[close,0]),
                 routes=int(((routes[:,0]>=a)&(routes[:,0]<b)).sum()),crossed_tree_planes=passed)
        # 端点采用控制器实际判定到点时的反馈；原始里程计可能滞后若干毫秒，另列时间差。
        if done:
            rec=arrived[i]
            fx,fy,fh=map(float,(rec['feedback_dx'],rec['feedback_dy'],rec['feedback_height']))
            row.update(control_end_xyz_m=[fx,fy,fh],control_remaining_xy_m=float(np.hypot(fx-goal,fy)))
        else:
            row.update(control_end_xyz_m=[None]*3,control_remaining_xy_m=None)
        data.append(row)
        for mark in (range(10,101,10) if direction>0 else range(90,-1,-10)):
            hits=ia[(meas[ia,0]-mark)*direction>=0]
            if not len(hits):continue
            j=hits[0]
            progress.append([i+1,mode,mark,*np.round([ts[j]-start,*meas[j],*raw[j,:2],err[j],yaw_error[j]],5)])
        progress.append([i+1,mode,'到点' if done else '中止',*np.round([ts[ii]-start,*meas[ii],*raw[ii,:2],err[ii],yaw_error[ii]],5)])
    ci=gap.argmin()
    stats=dict(**profile,folder=p.name,reason=reason,success=finished,legs_completed=completed,
        total_legs=10,target_distance_m=1000,segments=data,gps_fix=check['gps_max_fix'],
        disarmed=bool(truth['armed'][-1]==0),track_s=float(end-start),truth_xyz_m=actual[-1].tolist(),
        true_horizontal_path_m=float(cum[-1]),true_max_x_m=float(actual[:,0].max()),
        return_to_start_xy_m=float(np.linalg.norm(actual[-1,:2])),last_leg_goal_error_m=data[-1]['goal_error_m'],
        estimate_xy_m=raw[-1,:2].tolist(),estimate_stamp_lag_s=float(end-ts[-1]),
        xy_rmse_m=rms(err),xy_p95_m=float(np.percentile(err,95)),xy_max_m=float(err.max()),
        x_rmse_m=rms(d[:,0]),y_rmse_m=rms(d[:,1]),z_rmse_m=rms(d[:,2]),yaw_rmse_deg=rms(yaw_error),
        height_range_m=[float(actual[:,2].min()),float(actual[:,2].max())],height_rmse_m=rms(actual[:,2]-1.),
        min_tree_gap_m=float(gap[ci]),closest_part=str(part[ci]),min_gap_xyz_m=actual[ci].tolist(),
        min_gap_leg=int(truth_ids[ci]),min_gap_track_s=float(ti[ci]-start),routes=len(routes),
        imu_hz=float(1/np.diff(imu[:,2]).mean()),cam_hz=float(1/np.diff(cam[:,2]).mean()),
        imu_median_delay_ms=float(np.median(imu[:,3]-imu[:,2])*1000),
        odom_age_p95_ms=float(np.percentile(cmd[:,-2],95)*1000),cloud_age_p95_ms=float(np.percentile(cmd[:,-1],95)*1000),
        routes_with_turns=log.count('resume after turn'),turn_hold_s=float(.05*ctrl[:,-1].sum()),
        crossed_tree_planes=len(tree_rows),min_all_gap_m=float(truth['gap'].min()),
        last_phase=str(truth['phase'][-1]),landing_xyz_m=xyz[-1].tolist() if truth['armed'][-1]==0 else None,
        truth_samples=len(t),vio_samples=len(f),imu_samples=len(imu),camera_pairs=len(cam))
    # 把飞控当时可用的高度和同一时刻的仿真真值对照；同时记录回报数据本身的帧龄。
    truth_at_command=interp(ctrl[:,0])
    height_error=ctrl[:,1]-truth_at_command[:,2]
    i=int(abs(height_error).argmax())
    def height_entry(j):
        return dict(leg=int(which(ctrl[j,0])),nav_s=float(ctrl[j,0]-start),ros_relative_s=float(ctrl[j,0]),
                    sitl_s=float(ctrl[j,0]+t0),truth_xyz_m=truth_at_command[j].tolist(),
                    fc_report_m=float(ctrl[j,1]),age_ms=float(ctrl[j,2]*1000),fc_minus_truth_m=float(height_error[j]))
    stats.update(peak_fc_height_difference=height_entry(i),
                 lowest_height_at_command=height_entry(int(truth_at_command[:,2].argmin())),
                 fc_report_range_m=[float(ctrl[:,1].min()),float(ctrl[:,1].max())],
                 fc_height_feedback_rmse_m=rms(height_error),relative_visual_height_rmse_m=rms(raw[:,2]-meas[:,2]),
                 max_xy_error_nav_s=float(ts[err.argmax()]-start),max_xy_error_leg=int(vio_ids[err.argmax()]))
    table(p/'定高核对.csv','单程,导航秒,SITL秒,真值X米,真值Y米,真值高度米,飞控回报米,回报减真值米,高度帧龄毫秒'.split(','),
          np.round(np.column_stack((which(ctrl[:,0]),ctrl[:,0]-start,ctrl[:,0]+t0,truth_at_command,ctrl[:,1],height_error,1000*ctrl[:,2])),6))
    assert abs(sum(row['path_m'] for row in data)-cum[-1])<.01
    table(p/'逐段结果.csv','单程,方向,到点,目标X米,耗时秒,水平航程米,累计航程米,真值X米,真值Y米,真值高度米,最后估计X米,最后估计Y米,估计滞后毫秒,距本段目标米,判定到点时控制估计剩余米,控制估计X米,控制估计Y米,飞控回报高度米,水平定位RMSE米,末次定位误差米,定高RMSE米,末次航向误差度,最小净距下界米,最近部件,最近时X米,规划数,沿X越过挡路树数'.split(','),
         ([v if not isinstance(v,float) else round(v,6) for v in [r['leg'],r['direction'],'是' if r['completed'] else '否',
           r['target_x_m'],r['duration_s'],r['path_m'],r['total_path_m'],*r['truth_xyz_m'],*r['estimate_xy_m'],
           r['position_lag_ms'],r['goal_error_m'],r['control_remaining_xy_m'],*r['control_end_xyz_m'],r['xy_rmse_m'],r['xy_last_error_m'],r['height_rmse_m'],
           r['yaw_last_deg'],r['min_gap_m'],r['closest'],r['min_gap_x_m'],r['routes'],r['crossed_tree_planes']]] for r in data))
    table(p/'进度.csv','单程,方向,标记X米,导航秒,真值X米,真值Y米,真值高度米,估计X米,估计Y米,水平定位误差米,航向误差度'.split(','),progress)
    table(p/'逐树净距.csv','单程,方向,树干X米,树干Y米,树干宽度米,通过时横向偏移米,附近净距下界米,最近部件'.split(','),tree_rows)
    idx=np.searchsorted(ctrl[:,0],ts,side='right')-1
    alt=np.where(idx<0,np.nan,ctrl[idx,1])
    series=np.column_stack((vio_ids,ts-start,meas,raw,alt,d,err,yaw_error,np.interp(ts,ti,gap)))
    table(p/'定位与高度.csv','单程,导航秒,实际X米,实际Y米,实际高度米,估计X米,估计Y米,视觉高度米,飞控回报高度米,定位X误差米,定位Y误差米,定位Z误差米,水平误差米,航向误差度,插值净距下界米'.split(','),np.round(series,6))
    # 逐行索引真实日志。无 ROS 时间戳的行只提供行号，不从相邻异步输出猜时间。
    import re
    lines=(p/'launch.log').read_text(errors='replace').splitlines()
    events=[]
    for k,line in enumerate(lines,1):
        clean=re.sub(r'\x1b\[[0-9;]*m','',line)
        if 'last_progress_time_ ERROR' in clean: kind='EGO 进度报错'
        elif 'This refined trajectory hits obstacles' in clean: kind='候选轨迹触障'
        elif 'final_plan_success=0' in clean: kind='本次规划未成功'
        elif '[ERROR]' in clean: kind='ROS 错误'
        elif '[FATAL]' in clean: kind='ROS 严重错误'
        else:continue
        stamp=re.search(r'\[\d+\.\d+, (\d+\.\d+)\]',clean)
        nav_time=round(float(stamp.group(1))-800.-start,6) if stamp else ''
        events.append([k,kind,nav_time,clean])
    table(p/'日志索引.csv',['launch.log行号','类型','相对导航开始秒（空白表示无时间戳）','原文'],events)
    stats.update(ego_plan_success=sum('final_plan_success=1' in x for x in lines),
                 ego_plan_failed=sum('final_plan_success=0' in x for x in lines),
                 ego_obstacle_messages=sum('This refined trajectory hits obstacles' in x for x in lines),
                 ego_progress_times_nav_s=sorted(set(e[2] for e in events if e[1]=='EGO 进度报错')),
                 cloud_transform_failure_lines=sum('Error converting output dataset' in x for x in lines))
    (p/'metrics.json').write_text(json.dumps(stats,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in stats.items() if k!='segments'},ensure_ascii=False))
    plot(p,stats,trees,r0,ti-start,actual,ts-start,err,gap,truth_ids,raw,alt)

def plot(p,s,trees,r0,t,actual,ts,err,gap,ids,raw,alt):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    import matplotlib.ticker as mt
    from matplotlib import font_manager
    font=next((n for n in ['Noto Sans CJK SC','Noto Sans CJK JP','WenQuanYi Zen Hei','WenQuanYi Micro Hei','Droid Sans Fallback'] if any(x.name==n for x in font_manager.fontManager.ttflist)),None)
    def tr(c,e):return c if font else e
    if font:
        plt.rcParams['font.family']=font
        plt.rcParams['axes.unicode_minus']=False
    plt.rcParams.update({'font.size':10,'axes.edgecolor':'#CBD5E1','axes.labelcolor':'#334155','text.color':'#12273C',
        'xtick.color':'#475569','ytick.color':'#475569','axes.spines.right':False,'axes.spines.top':False})
    blue,orange,green,red='#1565ac','#be5500','#007d6f','#b42736'
    fig=plt.figure(figsize=(13.6,12.6),facecolor='white')
    gs=fig.add_gridspec(6,1,height_ratios=[2.5,1.1,1.15,1.,1.2,1.],hspace=.58,left=.086,right=.966,top=.855,bottom=.065)
    axes=[fig.add_subplot(g) for g in gs]
    status=tr('完成','Complete') if s['success'] else tr('未完成','Incomplete')
    fig.text(.05,.958,tr('树林往返飞行','Forest shuttle flight')+'   |   '+status+'   '+str(s['legs_completed'])+'/10',fontsize=21,weight='bold',va='top')
    fig.text(.05,.903,tr('水平航程','Horizontal path')+'  %.2f m     /     '%s['true_horizontal_path_m']+tr('水平定位 RMSE','XY RMSE')+'  %.3f m     /     '%s['xy_rmse_m']+tr('最小净距下界','Min. gap bound')+'  %.3f m     /     '%s['min_tree_gap_m']+'SITL    GPS off    batch 2    seed 23',fontsize=11,color='#445972')
    ax=axes[0]
    for x,y,r,z in trees:
        ax.add_patch(Rectangle((x-r0[0]-r,y-r0[1]-r),2*r,2*r,facecolor='#9cae91',edgecolor='#718369',lw=.6,alpha=.78))
    for i in range(1,int(ids.max())+1):
        m=ids==i
        ax.plot(actual[m,0],actual[m,1],lw=1.4,color=blue if i%2 else orange,alpha=.9,label=tr('去程真值','Outbound') if i==1 else tr('回程真值','Inbound') if i==2 else None)
    ax.scatter(actual[-1,0],actual[-1,1],c=red,marker='X',s=58,zorder=4,label=tr('导航结束','End of navigation'))
    ylim=max(4,np.max(np.abs(actual[:,1]))+.6)
    ax.set(xlim=(-3,103),ylim=(-ylim,ylim),xlabel=tr('沿初始机头方向 X (m)','Initial forward axis X (m)'),ylabel=tr('横向 Y (m)','Lateral Y (m)'))
    ax.xaxis.set_major_locator(mt.MultipleLocator(10))
    ax.legend(ncol=3,loc='upper left',fontsize=9,framealpha=.9)
    for a in axes:
        a.grid(True,color='#dce5ee',linewidth=.6);a.set_axisbelow(True)
    for a in axes[1:]:
        a.set_xlim(0,max(1,t[-1]))
        for j,seg in enumerate(s['segments']):
            t1=seg['start_s']-s['segments'][0]['start_s']
            t2=seg['end_s']-s['segments'][0]['start_s']
            a.axvspan(t1,t2,color=orange if j%2 else blue,alpha=.045)
            if j:a.axvline(t1,color='#8799a5',lw=.8,ls='--')
    axes[1].plot(t,actual[:,0],color=blue,lw=2,label=tr('真值','Truth'))
    axes[1].plot(ts,raw[:,0],color=orange,lw=1,ls='--',label='OpenVINS')
    axes[1].legend(frameon=False,ncol=2,fontsize=9,loc='lower right',bbox_to_anchor=(1.,1.),borderaxespad=0)
    axes[1].set_ylabel('X (m)')
    axes[2].plot(t,actual[:,1],color=blue,lw=1.5)
    axes[2].plot(ts,raw[:,1],color=orange,lw=1.15,ls='--')
    axes[2].set_ylabel('Y (m)')
    axes[3].plot(ts,err,color=orange,lw=1.35)
    axes[3].scatter(ts[err.argmax()],err.max(),color=red,s=30,zorder=5)
    axes[3].set_ylabel(tr('水平误差 (m)','XY error (m)'));axes[3].set_ylim(bottom=0)
    axes[4].plot(t,actual[:,2],color=blue,lw=1.2,label=tr('真实高度','Truth'))
    axes[4].plot(ts,alt,color=green,lw=.95,label=tr('飞控回报','FC feedback'))
    axes[4].plot(ts,raw[:,2],color=orange,lw=.95,alpha=.85,label=tr('视觉高度','OpenVINS'))
    axes[4].axhline(1,color='#6a7e91',lw=.8,ls='--')
    axes[4].set_ylabel(tr('高度 (m)','Height (m)'));axes[4].legend(frameon=False,ncol=3,fontsize=9,loc='lower right',bbox_to_anchor=(1.,1.),borderaxespad=0)
    axes[5].plot(t,gap,color=green,lw=1.2)
    k=gap.argmin()
    axes[5].scatter(t[k],gap[k],color=red,s=35,zorder=4)
    axes[5].set_ylim(bottom=-.05)
    axes[5].set_ylabel(tr('净距下界 (m)','Gap bound (m)'));axes[5].set_xlabel(tr('导航时间 (s)','Navigation time (s)'))
    fig.text(.086,.879,tr('俯视轨迹（横向放大）    绿色方块为树干    虚线分隔各单程','Top view (lateral axis enlarged)    Green squares represent trunks    Dashed dividers mark legs'),fontsize=10,color='#475569')
    fig.savefig(str(p/'flight.png'),dpi=150)
    fig.savefig(str(p/'preview.png'),dpi=78)
    plt.close(fig)
if __name__=='__main__':
    main(Path(sys.argv[1]))

