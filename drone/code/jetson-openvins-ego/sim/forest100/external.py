"""仿真专用。飞控水平位置和三轴速度均来自 OpenVINS，气压计定高，罗盘定航向。"""
from sitl_link import mav
from scipy.spatial.transform import Rotation
import numpy as np
wanted={'SIM_GPS_DISABLE':1,'SIM_GPS2_DISABLE':1,'GPS1_TYPE':0,'GPS2_TYPE':0,
        'VISO_TYPE':1,'EK3_SRC1_POSXY':6,'EK3_SRC1_VELXY':6,'EK3_SRC1_VELZ':6,
        'EK3_SRC1_POSZ':1,'EK3_SRC1_YAW':1}
class External:
    def __init__(self,out):
        self.last=-1
        self.sent=-1
        self.params={}
        self.used=set()
        self.fix=0
        self.prearm=None
        self.origin=False
        self.path=out
        self.messages=[]
        self.local=[]
    def receive(self,m,t):
        k=m.get_type()
        if k=='SYS_STATUS':
            flag=mav.MAV_SYS_STATUS_PREARM_CHECK
            ok=bool(m.onboard_control_sensors_enabled & m.onboard_control_sensors_health & flag)
            if ok and self.prearm is None:print('prearm passed',t)
            self.prearm=t if ok else None
        if k=='PARAM_VALUE' and m.param_id in wanted:
            self.params[m.param_id]=m.param_value
        if k=='STATUSTEXT' and 'is using external nav data' in m.text:
            self.used.add(m.text)
        if k=='GPS_GLOBAL_ORIGIN':self.origin=True
        if k in ('GPS_RAW_INT','GPS2_RAW'):
            self.fix=max(m.fix_type,self.fix)
            if self.fix>=2:raise RuntimeError('意外收到卫星定位')
        if k=='LOCAL_POSITION_NED':self.local.append([t,m.x,m.y,m.z,m.vx,m.vy,m.vz])
    def update(self,link,t,start,fc):
        if not link.verified(t):return
        if t-self.last>1:
            self.last=t
            for name in wanted.keys()-self.params.keys():
                link.codec.param_request_read_send(link.system,1,name.encode(),-1)
            # 单次静态原点，供 EKF 建本地坐标用，不随飞行位置更新。
            if not self.origin and t>7:
                link.codec.set_gps_global_origin_send(link.system,-353632610,1491652300,584000)
            if int(t)%5==0:print('EKF',round(t,2),link.ekf_flags,'origin',self.origin,'external',len(self.used),'samples',len(self.messages),'params',self.params)
        if self.params!=wanted or not fc or t-self.sent<.02999:return
        sample=fc[-1]
        if t-start-sample[0]>.15 or (self.messages and sample[0]<=self.messages[-1][1]):return
        self.sent=t
        # ROS 世界和机身都是前左上。MAVLink 位置为本地前右下，速度为机身前右下。
        flip=np.array([1.,-1.,-1.])
        p=flip*sample[1:4]
        qx,qy,qz,qw=sample[8:12]
        vel=flip*Rotation.from_quat(sample[8:12]).inv().apply(sample[4:7])
        rate=flip*sample[12:15]
        if not np.isfinite(sample).all():raise RuntimeError('无效视觉数据')
        cov=[float('nan')]+[0.]*20
        link.codec.odometry_send(round(1e6*(start+sample[0])),mav.MAV_FRAME_LOCAL_FRD,
            mav.MAV_FRAME_BODY_FRD,*p,[qw,qx,-qy,-qz],*vel,*rate,cov,cov,0,mav.MAV_ESTIMATOR_TYPE_VIO,0)
        self.messages.append([t,sample[0],*p,*vel])
    def save(self):
        import json
        for tag,rows,header in [('external',self.messages,'t,stamp,x,y,z,vx_body,vy_body,vz_body'),
                                ('local',self.local,'t,x,y,z,vx,vy,vz')]:
            np.savetxt(self.path/(tag+'.csv'),rows,delimiter=',',header=header)
        (self.path/'verification.json').write_text(json.dumps(dict(params=self.params,
            gps_max_fix=self.fix,external=sorted(self.used),origin=self.origin,
            odometry=len(self.messages),local=len(self.local)),indent=2)+'\n')
