"""沿用既有阈值 2 和 5 的统计近似，单位为秒。真值只用于合成观测。"""
import numpy as np
import os, json
PROFILES = {'ideal':'理想', 'noise':'100 Hz 加噪', 'rate79':'79 Hz 无噪',
            'noise79':'79 Hz 加噪', 'batch2_nobias':'阈值2 无偏置',
            'batch2':'阈值2', 'batch5':'阈值5'}
def schedule(mode,seed,T):
    n=int(100*(T+1))
    r=np.random.RandomState(seed+1024)
    cam=np.arange(0,T+.001,.05)
    # 新组使用等间隔采样，便于单独对照频率。批量组还含采样抖动、图像延迟。
    if mode in ('A','D','rate79','noise79'):
        ts=np.arange(n)/(100. if mode in ('A','D') else 79.15)
        return ts,ts,cam,cam
    # 复刻平均采样间隔，只模拟分批到达，采集戳保持不变
    ts=np.arange(n)/79.15
    ts+=np.clip(r.normal(0,.00135,n),-.00245,.00245);ts[0]=0.
    # 两组相机延时共用，绝不通过改时间戳减延迟
    cc=cam+np.clip(.034+r.normal(0,.0059,len(cam)),.025,.047)
    b=5 if mode=='B' else 2
    idx=np.arange(b-1,n,b)
    late=np.clip((.0267 if b==5 else .0328)+r.normal(size=len(idx))*(.008 if b==5 else .0057),.005,.061)
    # 已测图像时刻的等待时间短于无关联分批模型。以两个批次群体拟合条件延迟，属于统计近似。
    if b==2:
        aligned=np.unique(np.searchsorted(ts,cam)//b)
        late=.03735+(late-.0328)*.65
        late[aligned]-=.0092
    delivery=np.maximum.accumulate(ts[idx]+late).repeat(b)
    return ts[:len(delivery)],delivery,cam,cc
class Feed:
    def __init__(self,work):
        self.kind=os.environ.get("PROFILE","batch2")
        self.seed=int(os.environ.get("SEED","23"))
        self.mode={'ideal':'A','batch2':'C','batch5':'B','noise':'D','batch2_nobias':'C',
                   'rate79':'rate79','noise79':'noise79'}[self.kind]
        # 预先生成足够长的连续时序。保留原 220 秒试验的随机采样及分批延迟前缀。
        ts,ta,cs,ca=schedule(self.mode,self.seed,1920)
        ts0,ta0,cs0,ca0=schedule(self.mode,self.seed,220)
        assert np.array_equal(ts[:len(ts0)],ts0) and np.array_equal(cs[:len(cs0)],cs0)
        ta[:len(ta0)]=ta0
        ca[:len(ca0)]=ca0
        np.maximum.accumulate(ta,out=ta)
        np.maximum.accumulate(ca,out=ca)
        assert np.all(ta>=ts) and np.all(ca>=cs)
        self.events=sorted([(round(a,9),0,j,round(ts[j],9)) for j,a in enumerate(ta)]
                          +[(round(a,9),1,j,round(cs[j],9)) for j,a in enumerate(ca)])
        self.err=np.random.RandomState(self.seed).normal(0,[.022,.015,.0195,.00157,.00131,.00157],(len(ts),6))
        # 0.27 只代表单个静止方向重力缺口的等效偏置，未做六面标定。
        if self.kind in ('batch2','batch5'):self.err[:,0]+=.27
        if self.mode in ('A','rate79'):self.err.fill(0)
        self.j=0
        self.clock=-1.
        self.sent=[]
        self.work=work
        (work/'profile.json').write_text(json.dumps(dict(profile=self.kind,seed=self.seed,
            batch={'B':5,'C':2}.get(self.mode,1),bias=float(self.kind in ('batch2','batch5'))*.27,
            control=os.environ.get('CONTROL_MODE','legacy'),noise=self.mode not in ('A','rate79'))))
    def due(self,t):
        while self.events[self.j][0]<=t+1e-10:
            now,typ,i,capture=self.events[self.j]
            assert now>=capture and now>=self.clock
            self.j+=1
            self.sent.append([typ,i,capture,now])
            yield now,typ,i,capture
    def save(self):
        np.savetxt(self.work/'delivery.csv',self.sent,delimiter=',',header='type_0imu_1stereo,index,capture_s,delivery_s',fmt='%.9f')
