"""用真实 SITL 运动合成带纹理的双目、深度和相机 IMU。控制端只用 ROS 输出。"""
from predict import feedback_state, N_HISTORY
import os,time,cv2,rospy,yaml
from pathlib import Path
from scipy.spatial.transform import Rotation
from scipy.interpolate import BSpline
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped,PoseWithCovarianceStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo,Image,Imu,PointCloud2
from ego_planner.msg import Bspline
import numpy as np
cv2.setNumThreads(1)
work=Path(os.environ['SIMDIR'])
closed=True
control=os.environ.get('CONTROL_MODE','legacy')
if control not in ('legacy','heading','altitude','both'):
    raise ValueError('CONTROL_MODE 仅支持 legacy / heading / altitude / both')
heading_follow=control in ('heading','both')
alt_hold=control in ('altitude','both')
# 绕墙实测运动方向的变化速度 P95 约 42–50 度/秒。仅供本地仿真跟随使用。
YAW_GAIN=4.5
YAW_DAMP=.25
YAW_PENDING_S=.25
YAW_PREVIEW_S=.36
YAW_LIMIT=.95
TURN_STOP_DEG=65.
geo=yaml.safe_load(open("config/airframe_geometry.yaml"))
rig=yaml.safe_load(''.join(open("config/openvins/kalibr_imucam_chain.yaml").readlines()[1:]))
F=np.array(geo['nominal_geometry']['rotation_fc_from_imu'],float)
offset=np.array(geo['nominal_geometry']['imu_in_fc_m'])
cams=[np.array(rig['cam%d'%i]['T_imu_cam']) for i in range(2)]
fx,fy,cx,cy=rig['cam1']['intrinsics']
K=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
ys,xs=np.mgrid[0:400:8,0:640:8]
def texture(j):
    g=np.random.RandomState(j)
    a=np.zeros((1024,1024),np.float32)
    for n,k in [(48,36),(148,50),(350,44),(820,22)]:
        a+=cv2.resize(g.randn(n,n).astype(np.float32),(1024,1024))*k
    return np.uint8(np.clip(125+a,5,250))
tex=[texture(1017+i) for i in range(4)]
# 给定相机中心与世界平面，构建平面到双目图像的逆映射
def warp(c,axis,val,uv,dens,src):
    az=rays[axis]
    def line(q):return dens*(c[q]*az+(val-c[axis])*rays[q])
    H=np.array([line(uv[0]),line(uv[1]),az])
    return cv2.warpPerspective(tex[src],H,(640,400),flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP,borderMode=cv2.BORDER_WRAP)
def polygon(c,pts):
    rays2=(K@R.T)@(np.array(pts)-c).T
    return np.int32(np.round((rays2[:2]/rays2[2]).T).clip(-30000,30000))
def render(p,i):
    c=p+WF@cams[i][:3,3]
    a=warp(c,0,7.5,[1,2],90,1)
    if c[0]<2.39:
        m=np.zeros_like(a)
        for j,side in enumerate((-.75,.75)):
            if c[1]*np.sign(side)>.75 and c[0]<2.35:
                points=[[x,side,z] for x,z in [(2.4,-1.85),(2.4,3.85),(2.5,3.85),(2.5,-1.85)]]
                cv2.fillConvexPoly(m,polygon(c,points),255)
                cv2.copyTo(warp(c,1,side,[0,2],130,2+j),m,a)
        m.fill(0)
        points=[[2.4,y,z] for y,z in [(-.75,-1.85),(-.75,3.85),(.75,3.85),(.75,-1.85)]]
        cv2.fillConvexPoly(m,polygon(c,points),255)
        cv2.copyTo(warp(c,0,2.4,[1,2],155,0),m,a)
    return a
def depth(p):
    c=p+WF@cams[1][:3,3]
    # 稀疏右目深度，射线与墙体前面、两侧、背景取最近正交点
    near=np.full(xs.size,-1e8);far=np.full(xs.size,1e8)
    for ii,lo,hi in [(0,2.4,2.5),(1,-.75,.75),(2,-1.85,3.85)]:
        v=(lo-c[ii])/dr[ii]; w=(hi-c[ii])/dr[ii]
        near=np.maximum(near,np.minimum(v,w));far=np.minimum(far,np.maximum(v,w))
    d=(7.5-c[0])/dr[0]
    d=np.where((far>=near)&(near>0),np.minimum(near,d),d)
    z=np.zeros((400,640),np.uint16);z[ys,xs]=np.round(d.reshape(xs.shape)*1000).clip(0,65535).astype('uint16')
    return z
def stamp(t):return rospy.Time(800+int(t),int(round((t-int(t))*1e9)))
def sec(v):return (v.to_nsec()-800000000000)/1e9
rospy.init_node('flight_comparison',anonymous=True,disable_signals=True)
assert rospy.get_param('/use_sim_time')
fc=[];tracks=[];poses=[];clouds=[];raw=[];base=time.monotonic()
clock=rospy.Publisher('/clock',Clock,queue_size=100)
ip=rospy.Publisher('/oak/imu/data',Imu,queue_size=500,tcp_nodelay=True)
eyes=[rospy.Publisher('/oak/'+w+'/image_rect',Image,queue_size=8,tcp_nodelay=True) for w in ['left','right']]
def xyz(v):return [v.x,v.y,v.z]
def newfc(m):
    q=m.pose.pose.orientation
    v=Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(xyz(m.twist.twist.linear))
    fc.append([sec(m.header.stamp),*xyz(m.pose.pose.position),*v,sec(rospy.Time.now()),q.x,q.y,q.z,q.w,*xyz(m.twist.twist.angular)])
def route(m):
    k=m.order
    b=BSpline(np.array(m.knots),np.array([xyz(p) for p in m.pos_pts]),k)
    tracks.append((sec(m.start_time),b,b.derivative(1),b.derivative(2),b.t[-k-1],sec(rospy.Time.now())))
features=[]
def newpose(m):
    # poseimu 为视觉更新时刻的 IMU 位姿，记录协方差，不参与控制。
    c=m.pose.covariance
    poses.append([sec(m.header.stamp),c[0],c[7],c[14],c[35]])
def used_features(m):
    # OpenVINS 该点云按发布时间打戳，只统计更新后保留的点数。
    features.append([sec(m.header.stamp),m.width*m.height])
subs=[rospy.Subscriber('/ov_msckf/poseimu',PoseWithCovarianceStamped,newpose,queue_size=100),rospy.Subscriber('/candidate/odom_fc',Odometry,newfc,queue_size=100,tcp_nodelay=True)]
if closed:
    subs.append(rospy.Subscriber('/ov_msckf/points_msckf',PointCloud2,used_features,queue_size=50))
    dp=rospy.Publisher('/oak/stereo/image_raw',Image,queue_size=6)
    cp=rospy.Publisher('/oak/right/camera_info',CameraInfo,queue_size=6)
    gp=rospy.Publisher('/move_base_simple/goal',PoseStamped,queue_size=1)
    subs += [rospy.Subscriber('/candidate/bspline',Bspline,route,queue_size=20),rospy.Subscriber('/candidate/cloud_global',PointCloud2,lambda m:clouds.append((sec(m.header.stamp),m.width*m.height)),queue_size=10)]
def image_msg(h,arr,mono=True):
    m=Image()
    m.header.stamp=h;m.height=400;m.width=640
    m.encoding='mono8' if mono else '16UC1';m.step=640 if mono else 1280;m.data=arr.tobytes()
    return m
def stereo(j,t,p):
    h=stamp(t)
    for k in range(2):
        im=image_msg(h,render(p,k));im.header.frame_id='oak_'+('left' if not k else 'right')+'_camera_optical_frame'
        eyes[k].publish(im)
    if closed and j%2==0:
        z=image_msg(h,depth(p),False)
        z.header.frame_id='oak_right_camera_optical_frame'
        info=CameraInfo(); info.header=z.header;info.width=640;info.height=400;info.K=K.ravel().tolist()
        info.P=np.c_[K,[0,0,0]].ravel().tolist();info.R=np.eye(3).ravel().tolist()
        info.distortion_model='plumb_bob';info.D=[0.]*5
        cp.publish(info);dp.publish(z)
def ready():
    needed=[ip,*eyes,*subs[:2]]+([dp,cp,gp] if closed else [])
    return all(x.get_num_connections()>0 for x in needed)
for i in range(180):
    clock.publish(Clock(stamp(0)))
    if ready():break
    time.sleep(.1)
if not ready():raise RuntimeError('missing ROS input link '+str([(x.resolved_name,x.get_num_connections()) for x in [ip,*eyes,*subs]]))
time.sleep(.5)
from sensor_model import Feed
feed=Feed(work)
samples=[]
snapshots={}
def advance(when):
    if when>feed.clock:
        clock.publish(Clock(stamp(when)))
        feed.clock=when
last_w=None
last_t=0.
frame=0
est=[]
cmd=[]
controls=[]
target=np.array([4.6,0.,1.])
# 仅在这个独立的仿真中使用，读取已启动的 EGO 上限，避免两端重复设置不同速度。
max_speed=float(rospy.get_param('/candidate_ego/manager/max_vel'))
if not 0<max_speed<=1.2:raise RuntimeError('本仿真仅验证到 1.2 m/s')
(work/'speed.txt').write_text(str(max_speed))
last_cmd=-1.
arrived=None
matched=os.environ['CAMERA_PATH']=='matched'
lead=float(os.environ['LEAD_S'])
sensor_path=[]
def sense(t,body,B,a,w,lever,sensor):
    global last_w,last_t,frame,WF,R,rays,dr
    # 加速度为机体系比力，补上相机相对动力学中心的转动项，避免重复加重力。
    arm=lever+offset
    alpha=(w-last_w)/(t-last_t) if last_w is not None else np.zeros(3)
    last_w,last_t=w,t
    v=F.T@(a+np.cross(alpha,arm)+np.cross(w,np.cross(w,arm)))
    samples.append(np.r_[v,F.T@w])
    # 真值只用于成像、碰撞检查和事后评估，飞控中心轨迹相对初始 IMU 原点。
    truth=body-arm
    est.append([t,*truth])
    # IMU 为平滑后的模拟传感器读数，匹配组只改变双目和深度的合成位置。
    sensor_path.append([t,*(sensor-arm)])
    optical=sensor-arm if matched else truth
    # 缓存采集时的相机位置及姿态，延迟到达不改变图像内容和时间戳。
    assert abs(frame/100.-t)<1e-6
    if frame%5==0:snapshots[frame//5]=(optical.copy(),B.copy())
    for when,kind,j,ts in feed.due(t):
        advance(when)
        if kind==0:
            # 按采集时刻插值 100 Hz 合成惯性信号，成批发送仍保留各自时间戳。
            k=int(ts*100+1e-7)
            frac=max(0.,ts*100-k)
            vec=samples[k]
            if frac>1.e-7:vec=vec+(samples[k+1]-vec)*frac
            vec=vec+feed.err[j]
            m=Imu();m.header.stamp=stamp(ts);m.header.frame_id='oak_imu_frame'
            m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=vec[:3]
            m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=vec[3:]
            ip.publish(m)
        else:
            point,att=snapshots.pop(j)
            WF=att@F
            R=WF@cams[0][:3,:3]
            rays=R@np.linalg.inv(K)
            dr=rays@np.array([xs.ravel(),ys.ravel(),np.ones(xs.size)])
            stereo(j,ts,point+att@offset)
    advance(t)
    if frame%200==0:
        print('ros',round(t,3),'truth',truth.round(3),'vio',np.round(fc[-1][:4],3) if fc else None,'cloud',clouds[-1:] ,'plans',len(tracks))
    frame+=1
def begin(t):
    global sent
    if not fc or not clouds or not clouds[-1][1] or t-fc[-1][0]>.15 or t-clouds[-1][0]>.35:return False
    goal=PoseStamped();goal.header.stamp=stamp(t);goal.header.frame_id='global'
    goal.pose.orientation.w=1
    goal.pose.position.x,goal.pose.position.y,goal.pose.position.z=target
    gp.publish(goal);sent=t
    return True
def fresh_altitude(link,boot):
    # 高度流请求 5 Hz。控制端不沿用心跳的 3 秒超时。
    return (link.altitude is not None and np.isfinite(link.altitude)
            and 0 <= boot-link.samples.get('GLOBAL_POSITION_INT',-np.inf) <= .6)

def yaw_command(t,error,omega_z):
    # 仅补偿近几帧已发出而机头尚未转完的角度，避免把同一误差重复加到指令。
    # 历史使用仿真时间；控制间断后清空补偿。机体角速度左转为正，指令右转为正。
    pending=0.
    end=t
    for row in reversed(controls[-6:]):
        if end-row[0]>.075 or end<=t-YAW_PENDING_S:break
        pending+=row[3]*(end-max(row[0],t-YAW_PENDING_S))
        end=row[0]
    return float(np.clip(YAW_GAIN*(error-pending)+YAW_DAMP*omega_z,-YAW_LIMIT,YAW_LIMIT))

# 仅影响机头跟随对照。原地转向时冻结目标方向，禁止追赶继续走时的旧轨迹。
turn_heading=None
hold_point=None
await_route=False

def hold_for_route(t,link,boot,heading,height,p):
    global turn_heading,await_route
    error=heading-turn_heading
    error=np.arctan2(np.sin(error),np.cos(error))
    yaw_rate=0.
    if not await_route:
        if abs(error)>np.deg2rad(3):
            yaw_rate=yaw_command(t,error,fc[-1][14])
        elif t>tracks[-1][0]+tracks[-1][4]+.05:
            # EGO 的 EXEC_TRAJ 重规划从旧样条切入。等它自然结束后再用里程计起算。
            if not begin(t):return 'cannot renew trajectory'
            await_route=True
            print('renew goal after turn',t,'at',p)
    elif t-sent>3.:
        return 'no fresh trajectory'
    down=float(np.clip(1.1*(height-target[2]),-.30,.30)) if alt_hold else 0.
    link.velocity(boot,down=down,yaw_rate=yaw_rate)
    controls.append([t,height,boot-link.samples.get('GLOBAL_POSITION_INT',-np.inf),yaw_rate,1])
    cmd.append([t,len(tracks),*hold_point,*p,0.,0.,down,t-fc[-1][0],t-clouds[-1][0]])

def track(t,link,boot,alt0):
    global last_cmd,arrived,turn_heading,hold_point,await_route
    if t-last_cmd<.04999:return
    last_cmd=t
    if not fc or not 0<=t-fc[-1][0]<=.16:return 'stale odometry'
    if not clouds or t-clouds[-1][0]>.35:return 'stale cloud'
    if alt_hold and not fresh_altitude(link,boot):return 'stale altitude'
    if not tracks:
        link.velocity(boot)
        return 'no trajectory' if t-sent>3. else None
    hist=fc[-N_HISTORY:]
    p,v,*_=feedback_state(hist,t,'ca')
    st,b,bv,_,duration,received=tracks[-1]
    # 本场景只验证 1 m 定高绕墙，三维越障仍用原控制模式。
    height=link.altitude-alt0 if fresh_altitude(link,boot) and alt0 is not None else np.nan
    distance=p-target
    if alt_hold:distance[2]=height-target[2]
    heading=Rotation.from_quat(hist[-1][8:12]).as_euler('xyz')[2]
    if turn_heading is not None:
        if not await_route or st<sent or received<sent or st>t:
            return hold_for_route(t,link,boot,heading,height,p)
        # 时间新、起点也近才允许恢复平移，过期保护和到点标准保持原样。
        if np.linalg.norm(b(0)-p)>.25:return 'new route start too far'
        print('resume after turn',t,'route',st,'start gap',np.linalg.norm(b(0)-p))
        turn_heading=None
        await_route=False
    if t>st+duration+.5 and np.linalg.norm(distance)>.25:return 'expired trajectory'
    u=np.clip(t-st,0,duration)
    desired=b(u)
    # 样条速度前馈 + 位置误差反馈。世界前左上转为水平机头前右下。
    # 只预读当前已收到的一条有效样条的水平速度，不提前位置目标、时间戳或终点判定。
    ref_v=bv(u) if 0<=t-st<duration else np.zeros(3)
    if lead>0 and 0<=t-st<duration:
        ref_v[:2]=bv(min(u+lead,duration))[:2]
    speed=ref_v+1.1*(desired-p)
    if alt_hold:
        # 先算独立高度指令，再给水平速度分配余量，VIO 的 z 不参与限速。
        speed[2]=np.clip(1.1*(target[2]-height),-.30,.30)
        xy_max=np.sqrt(max(0.,max_speed**2-speed[2]**2))
        speed[:2]*=min(1.,xy_max/max(1.e-9,np.linalg.norm(speed[:2])))
    else:
        speed*=min(1.,max_speed/max(1.e-9,np.linalg.norm(speed)))
        speed[2]=np.clip(speed[2],-.4,.4)
    body=Rotation.from_euler('z',-heading).apply(speed)*[1,-1,-1]
    if not np.isfinite(body).all():return 'invalid speed'
    yaw_rate=0.
    # 机头跟随同一条样条的前视切线，不追逐位置纠偏造成的侧移和末端反向刹车。
    if heading_follow and np.hypot(*body[:2])>=.08:
        # 机头响应快于平移，独立选择较短的前视时间。末端减速时跟随实测速度，低速清零。
        tangent=bv(min(u+YAW_PREVIEW_S,duration))[:2] if 0<=t-st<duration else np.zeros(2)
        if np.linalg.norm(distance)<.5 and np.linalg.norm(tangent)<.25:
            tangent=v[:2]
    else:
        tangent=np.zeros(2)
    if np.linalg.norm(tangent)>=.08:
        error=heading-np.arctan2(tangent[1],tangent[0])
        error=np.arctan2(np.sin(error),np.cos(error))
        # 短弯连续跟随；近终点小幅刹车修正不触发重新规划。
        if abs(error)>np.deg2rad(TURN_STOP_DEG) and np.linalg.norm(distance)>.5:
            turn_heading=heading-error
            hold_point=p.copy()
            arrived=None
            print('turn in place',t,'error deg',np.rad2deg(error))
            return hold_for_route(t,link,boot,heading,height,p)
        yaw_rate=yaw_command(t,error,hist[-1][14])
    link.velocity(boot,*body,yaw_rate=yaw_rate)
    controls.append([t,height,boot-link.samples.get('GLOBAL_POSITION_INT',-np.inf),yaw_rate,0])
    cmd.append([t,len(tracks),*desired,*p,*body,t-hist[-1][0],t-clouds[-1][0]])
    if np.linalg.norm(distance)<.18 and np.linalg.norm(v)<.22:
        if arrived is None:arrived=t
        if t-arrived>=.55:return 'goal'
    else:arrived=None
def save():
    feed.save()
    if heading_follow:
        (work/'steering.txt').write_text(f'{YAW_GAIN} {YAW_LIMIT} {TURN_STOP_DEG}\n')
        (work/'yaw_damping.txt').write_text(str(YAW_DAMP))
        (work/'yaw_pending_s.txt').write_text(str(YAW_PENDING_S))
        (work/'yaw_preview_s.txt').write_text(str(YAW_PREVIEW_S))
    for name,data,label in [('sensor',sensor_path,'t,x,y,z'),('fc',fc,'t,x,y,z,vx,vy,vz,arrive,qx,qy,qz,qw,wx,wy,wz'),('reference',est,'t,x,y,z'),
            ('commands',cmd,'t,plans,tx,ty,tz,x,y,z,forward,right,down,odom_age,cloud_age'),
            ('controls',controls,'t,fc_relative_altitude,alt_age,yaw_rate,turn_or_wait'),
            ('visual',poses,'t,variance_x,variance_y,variance_z,variance_yaw'),
            ('msckf',features,'publish_t,retained_points'),
            ('routes',[[v[0],v[4],v[5]] for v in tracks],'t,duration,arrival')]:
        np.savetxt(work/(name+'.csv'),data,delimiter=',',header=label)
    print('ROS totals',len(poses),len(fc),len(clouds),len(tracks),len(cmd))
    rospy.signal_shutdown('test finished')
