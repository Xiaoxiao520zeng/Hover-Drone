"""仅用于本地 ArduCopter 子进程。JSON 从机逐帧读取物理量，MAVLink 发送导航命令。"""
import csv,json,os,socket,struct,subprocess,time,sys,select
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
import geometry as g
from sitl_link import mav,SitlLink
here=Path(__file__).resolve().parent
out=Path(os.environ['SIMDIR'])
forest=sys.argv[1]=='forest'
from external import External,wanted as external_wanted
external=External(out)
flip=np.array([1.,-1.,-1.])
# 2 kg 均匀分布在无臂机身的长方体包络内，惯量和重心共用这一个几何模型。
lower=(g.xyz-g.half).min(0)
upper=(g.xyz+g.half).max(0)
lever=-(lower+upper)/2
(out/'geometry.json').write_text(json.dumps(dict(size_m=(upper-lower).tolist(),
    fc_from_com_m=lever.tolist(),camera=os.environ['CAMERA_PATH'],lead_s=float(os.environ['LEAD_S'])),indent=2))
# 统一碰撞、成像和目标所用的世界原点，初始时相机 IMU 位置为零。
with open('config/airframe_geometry.yaml') as fp:
    offset=np.array(yaml.safe_load(fp)['nominal_geometry']['imu_in_fc_m'])
imu_origin=lever+offset
rotors=np.array([i for i,n in enumerate(g.names) if n.startswith('sweep_')])
arms=g.poses[rotors,:2]
assert np.allclose(arms.mean(axis=0),0.) and np.allclose(abs(arms),abs(arms[0,0]))
params=dict(mass=2.,num_motors=4,diagonal_size=float(2*np.linalg.norm(arms[0])),
            disc_area=float(np.pi*np.sum(g.half[rotors,0]**2)))
# 无臂 SDF 只描述外形。用包络均匀长方体估计惯量作建模对照，绝非实测值。
size=upper-lower
params['moment_inertia']=(params['mass']/12.*(size@size-size**2)).tolist()
(out/'hover.json').write_text(json.dumps(params,indent=2)+'\n')
def clearance(p,B):
    # 对旋转后的盒子和圆柱分别求世界轴包围盒。间距是保守下界，零要复查。
    h=g.half@abs(B.T)
    cyl=~g.box
    h[cyl]=g.half[cyl,:1]*np.sqrt(np.maximum(0.,1-B[:,2]**2))+g.half[cyl,2:]*abs(B[:,2])
    # 按水平距离预选最近的树干，机体各部件旋转包围盒与树干逐一测距。
    nearby=np.sum((nav.trees[:,:2]-p[:2])**2,axis=1)
    trees=nav.trees[np.argpartition(nearby,7)[:7]]
    ctr=np.c_[trees[:,:2],(nav.ground+trees[:,3])*.5]
    half=np.c_[trees[:,2],trees[:,2],(trees[:,3]-nav.ground)*.5]
    dist=np.linalg.norm(np.maximum(abs((g.xyz@B.T+p)[:,None,:]-ctr)-half-h[:,None,:],0),axis=2).min(axis=1)
    idx=dist.argmin()
    return g.names[idx],dist[idx]

class Local(SitlLink):
    def __init__(self):
        super().__init__()
        self.pwm=[0]*4
    def receive(self,m,t):
        super().receive(m,t)
        external.receive(m,t)
        if m.get_type()=='SERVO_OUTPUT_RAW' and m.port==0:
            self.pwm=[getattr(m,'servo%d_raw'%k) for k in range(1,5)]
        if m.get_type()=='STATUSTEXT':
            print(round(t,3),m.text)
    def connect(self,server,t):
        # 不尝试已有端口或实机串口，只接受本轮回环连接。
        if self.sock is None and select.select([server],[],[],0)[0]:
            self.sock,_=server.accept()
            self.sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
            self.codec=mav.MAVLink(self,srcSystem=255,srcComponent=mav.MAV_COMP_ID_MISSIONPLANNER)
            self.codec.robust_parsing=True
        if self.sock is not None:self.poll(t)
def fly(proc,server,udp):
    link=Local()
    phase='init'
    start=0.
    last=-1.
    prev=-1.
    smooth=np.zeros(3)
    origin=None
    t0=None
    alt0=None
    result='pending'
    flags=mav.EKF_POS_HORIZ_ABS | mav.EKF_POS_VERT_ABS
    def change(name):
        nonlocal phase,start
        phase=name
        start=t
        print('state',round(t,3),phase,'alt',link.altitude,'armed',link.armed,'mode',link.mode,link.pwm)
    def land(reason):
        nonlocal result
        result=reason
        print('ending',reason)
        if phase=='track' and nav.heading_follow:link.velocity(t)
        link.command(t,mav.MAV_CMD_DO_SET_MODE,mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,mav.COPTER_MODE_LAND)
        change('land')
    with open(out/'truth.csv','w') as f:
        wr=csv.writer(f)
        wr.writerow('t phase x y z qw qx qy qz vx vy vz ax ay az wx wy wz part gap mode armed m1 m2 m3 m4'.split())
        # 保留每段 175 秒超时；额外预留起飞和落地时间。
        for k in range(1910000):
            # 仅给从机接口应答，主飞控采用自己的 PWM，SIM_JSON_MASTER 保持默认 0。
            packet=struct.pack('<HHI16H',18458,1000,k,*([0]*16))
            for attempt in range(60 if k<10 else 10):
                if proc.poll() is not None:raise RuntimeError('SITL 已退出，见 sitl.log')
                udp.sendto(packet,('127.0.0.1',9012))
                try:
                    state=json.loads(udp.recv(4096))
                    break
                except socket.timeout:pass
            else:raise RuntimeError('SITL 无物理回报')
            t=state['timestamp']
            if t<=prev:raise RuntimeError(('时钟异常',t,prev))
            # 与 SITL 的 smooth_sensors() 一致，按本步末速度积分，不对齐或回写真值。
            if prev>=0:smooth+=flip*state['velocity']*(t-prev)
            prev=t
            if k%5==0:link.connect(server,t)
            if k==0:acc=np.zeros(6);samples=0
            # 汇总 1 kHz 的角速度和比力，降低直接每十帧抽一帧造成的混叠。
            acc+=state['imu']['accel_body']+state['imu']['gyro']
            samples+=1
            if t-last<.00999:continue
            last=t
            if origin is None:origin=np.array(state['position'])
            q=state['quaternion']
            rotation=Rotation.from_quat(q[1:]+q[:1])
            # Noetic 原配 SciPy 使用 as_dcm，新版改名为 as_matrix。
            matrix=rotation.as_matrix() if hasattr(rotation,'as_matrix') else rotation.as_dcm()
            B=flip[:,None]*matrix*flip
            p=(np.array(state['position'])-origin)*flip+B@lever
            part,gap=clearance(p-imu_origin,B)
            a=flip*acc[:3]/samples
            w=flip*acc[3:]/samples
            acc.fill(0);samples=0
            wr.writerow([t,phase,*p,*q,*(flip*state['velocity']),*a,*w,part,gap,link.mode,int(link.armed),*link.pwm])
            elapsed=(t-t0-nav.leg_start) if phase=="track" else (t-start)
            if t>1900 or elapsed>(176 if phase=="track" else 55):raise RuntimeError((t,phase,link.acks,link.notice))
            if gap<=0:raise RuntimeError(('树干包围盒相交',t,part,p))
            # SITL 为整数微秒。去掉浮点减法尾差，避免把同刻里程计当成未来消息。
            if t0 is None and t>20:
                t0=t
                # 记录两套仿真时间的原点，按采集时间对齐真值。
                (out/'time_origin.txt').write_text(str(t0))
            if t0 is not None:
                nav.sense(round(t-t0,6),p,B,a,w,lever,smooth+B@lever)
                external.update(link,t,t0,nav.fc)
            # 本地仿真被请求结束时，保留视觉和 ROS 直到模拟飞控确认停机。
            if (out/'cancel').exists() and phase!='land':
                if not link.armed and phase!='arm':
                    print('interrupt before takeoff')
                    return
                if link.verified(t) and link.armed:
                    land('interrupted')
                continue
            if phase=='init':
                if (t>=15 and link.verified(t) and link.fresh('EKF_STATUS_REPORT',t)
                    and link.fresh('GLOBAL_POSITION_INT',t) and link.ekf_flags&flags==flags):
                    if not external.used or not external.origin or not nav.fc:continue
                    change('ready')
                continue
            if not link.verified(t):raise RuntimeError('SITL 心跳或仿真身份已过期')
            if phase=='ready' and t-start>=4:
                link.command(t,mav.MAV_CMD_DO_SET_MODE,mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,mav.COPTER_MODE_GUIDED)
                change('mode')
            elif phase=='mode' and link.mode==mav.COPTER_MODE_GUIDED:
                # 收到进入引导模式后的新自检结果，且视觉持续有效，才申请解锁。
                if external.prearm is None or not start<external.prearm<=t or t-external.prearm>1:continue
                if t-external.sent>.15 or external.params!=external_wanted:continue
                link.command(t,mav.MAV_CMD_COMPONENT_ARM_DISARM,1)
                change('arm')
            elif phase=='arm' and link.armed:
                # 定高只用起飞前的飞控相对高度作基准，禁止将真值传给控制器。
                if nav.alt_hold and not nav.fresh_altitude(link,t):
                    land('no takeoff altitude')
                    continue
                alt0=link.altitude
                link.command(t,mav.MAV_CMD_NAV_TAKEOFF,0,0,0,0,0,0,1.0)
                change('climb')
            elif phase in ('climb','hover','track'):
                if not link.armed or link.mode!=mav.COPTER_MODE_GUIDED:raise RuntimeError('意外退出引导')
                if phase=='climb' and nav.alt_hold and not nav.fresh_altitude(link,t):
                    land('stale climb altitude')
                elif phase=='climb' and link.altitude>(alt0 if nav.alt_hold else 0.)+.90:change('hover')
                elif phase=='hover' and t-start>=3:
                    if not forest:land('hover')
                    elif nav.begin(round(t-t0,6)):change('track')
                    elif t-start>8:land('no odom/cloud')
                elif phase=='track':
                    reason=nav.track(round(t-t0,6),link,t,alt0)
                    if reason:land(reason)
                    elif elapsed>175:land('timeout')
            elif phase=='land' and link.mode==mav.COPTER_MODE_LAND and not link.armed:
                change('finished')
                print('result',result,'final fc',p)
                if result not in ('goal','hover','interrupted'):raise RuntimeError(result)
                return
        raise RuntimeError('帧数超限')
import nav
with socket.socket() as server,socket.socket(type=socket.SOCK_DGRAM) as udp,open(out/'sitl.log','wb') as log:
    # 拒绝接入正在运行的其他 SITL。
    with socket.socket(type=socket.SOCK_DGRAM) as probe:probe.bind(('127.0.0.1',9012))
    udp.bind(('127.0.0.1',0))
    udp.settimeout(.15)
    server.bind(('127.0.0.1',0));server.listen(1)
    args=[str(Path(os.environ['SITL_DIR'])/'arducopter'),'--model','x:hover.json','--defaults',str(here.parent / "hover_sitl" / "copter.parm"),
          '--home=-35.363261,149.16523,584,0','--slave','1','--rate','1000','--speedup','5','-S',
          '--serial0=tcpclient:127.0.0.1:'+str(server.getsockname()[1]),'--rc-in-port=0']+[
          '--serial%d=none'%n for n in (1,2,3,4,5,6,7,8)]
    (out/'command.json').write_text(json.dumps(args))
    proc=subprocess.Popen(args,cwd=out,stdout=log,stderr=subprocess.STDOUT)
    try:fly(proc,server,udp)
    finally:
        proc.terminate()
        try:proc.wait(3)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
        external.save()
        nav.save()
