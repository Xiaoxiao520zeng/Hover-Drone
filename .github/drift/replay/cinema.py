"""Lay out a measured replay with a synchronized left-eye reconstruction."""
from studio import Render,camera
from recorded import *
from PIL import ImageDraw, ImageFont
from functools import lru_cache
import imageio_ffmpeg
import subprocess,sys,time,math
from scipy.ndimage import gaussian_filter1d

W,H=1600,900
W3,H3=1136,706
NAVY='#101c26'
PANEL='#172934'
INK='#122832'
WHITE='#f3f8f8'
MUTED='#aac3cb'
TEAL='#66e6cc'
ORANGE='#ffb569'
GRAY='#607884'
def hms(t):
    return '%02d:%05.2f'%(int(t//60),t%60)
@lru_cache(maxsize=120)
def font(size,bold=False,mono=False):
    if mono:
        file='/usr/share/fonts/truetype/dejavu/DejaVuSansMono'+('-Bold' if bold else '')+'.ttf'
        if not Path(file).is_file():mono=False
    if not mono:file='/usr/share/fonts/opentype/noto/NotoSansCJK-'+('Bold' if bold else 'Regular')+'.ttc'
    return ImageFont.truetype(file,size,index=0 if mono else 2)
def write(d,xy,text,size=22,col=WHITE,bold=False,anchor='lm',mono=False):
    d.text(xy,str(text),fill=col,font=font(size,bold,mono),anchor=anchor)
def pill(d,xy,text,bg=TEAL,col=INK,fs=18):
    w=int(font(fs,True).getlength(text))+28
    x,y=xy
    d.rounded_rectangle((x,y,x+w,y+fs+18),radius=9,fill=bg)
    write(d,(x+w/2,y+(fs+18)/2-1),text,fs,col,True,'mm')
def cross(d,x,y,c=TEAL):
    d.line((x-8,y,x+8,y),fill=c,width=2)
    d.line((x,y-8,x,y+8),fill=c,width=2)

class Board:
    def __init__(self,r):
        self.r=r
        self.m=m=r.m
        self.xy=m.p[m.idx,:2]
        self.tint=Image.new('RGB',(W,H),NAVY)
        self.past=gaussian_filter1d(m.p,.15*100,axis=0)
        self.header()
        self.i0=int(m.start*100+.5)
        self.rng=range(8)
    def header(self):
        d=ImageDraw.Draw(self.tint)
        d.rectangle((28,26,35,63),fill=TEAL)
        write(d,(53,42),'HOVER DRONE',28,WHITE,True)
        write(d,(282,42),'V2',24,TEAL,True,mono=True)
        d.line((348,28,348,62),fill=GRAY,width=2)
        write(d,(376,42),'100 米林地飞行回放',26,WHITE,True)
        write(d,(1569,43),'无 GPS     /     raw · batch2     /     种子 23',21,MUTED,False,'rm')
        d.rounded_rectangle((1178,88,1576,794),15,fill=PANEL)
        write(d,(1197,113),'左目画面重建',21,WHITE,True)
        write(d,(1556,114),'20 Hz',18,MUTED,False,'rm',True)
        write(d,(1197,393),'局部俯视',21,WHITE,True)
        write(d,(1556,394),'+X  →',18,MUTED,True,'rm')
        d.line((1197,604,1556,604),fill='#38505e')
        d.line((1197,695,1556,695),fill='#38505e')
        for x,y,a in [(1197,625,'相对高度'),(1389,625,'水平速度'),(1197,719,'树干净距下界'),(1389,719,'已通过树干')]:
            write(d,(x,y),a,18,MUTED)
        write(d,(26,819),'实际前进距离',18,MUTED,True)
        write(d,(1574,819),'100 m',18,MUTED,True,'rm',True)
        for x in self.m.blocks[:,0]:
            x=round(28+(x-self.m.p[0,0])*15.44)
            d.polygon([(x,837),(x-5,829),(x+5,829)],fill=ORANGE)
        write(d,(28,869),'外部视图按飞行记录渲染    ·    橙色标出挡路树干    ·    青线为实际轨迹',18,MUTED)
        write(d,(1572,869),'ArduCopter SITL    /    OpenVINS    /    EGO',18,MUTED,False,'rm')
    def local(self,im,p,B,step):
        b=Image.new('RGB',(360,166),'#0d202b')
        d=ImageDraw.Draw(b)
        mx=29.
        x0,y0=p[0]-4.45,0.
        def point(q):return (round((q[0]-x0)*mx),round(84.-q[1]*mx))
        for u in range(math.floor(x0),math.ceil(x0+13)):
            d.line((point((u,-3)),point((u,3))),fill='#233b47')
        for u in range(-2,3):d.line((point((x0,u)),point((x0+13,u))),fill='#233b47')
        for x,y,r,z in self.m.trees:
            if x<x0-1 or x>x0+13 or abs(y)>3.5:continue
            color='#e99e5b' if abs(y)<=r else '#42655e'
            d.rectangle([point((x-r,y+r)),point((x+r,y-r))],fill=color)
        xy=self.xy
        subs=np.flatnonzero((xy[:,0]>x0-.5)&(xy[:,0]<x0+13))
        a,b2=subs[0],subs[-1]
        d.line([point(q) for q in xy[a:b2+1:4]],fill='#507578',width=3)
        if step>a:
            d.line([point(q) for q in xy[a:step:4]]+[point(p)],fill=TEAL,width=4)
        x,y=point(p)
        d.ellipse((x-11,y-11,x+11,y+11),fill='#0d202b',outline=TEAL,width=1)
        yaw=np.arctan2(B[1,0],B[0,0])
        d.polygon([point(p[:2]+B[:2,:2]@pt) for pt in [[.36,0],[-.21,.22],[-.11,0],[-.21,-.22]]],fill=WHITE)
        d.line((308,151,337,151),fill=MUTED,width=2)
        write(d,(322,137),'1 m',13,MUTED,False,'mm',True)
        im.paste(b,(1197,421))
    def mission(self,t,speed=4,kind='rear',rot=0,freeze=False):
        m=self.m
        k=int(round(t*100))
        p,B=m.pose(t)
        s=t-m.start
        h=p[2]-m.p[0,2]
        x=p[0]-m.p[0,0]
        g=m.gap[k]
        past=int((m.pass_times<=t+1.e-6).sum())
        dt=10
        vel=np.linalg.norm(m.p[k+dt,:2]-m.p[k-dt,:2])/(dt*.02)
        im=self.tint.copy()
        frame=self.r.follow(t,kind,rot)
        im.paste(frame,(26,88))
        self.local(im,p,B,k-self.i0)
        cam=Image.fromarray(m.view(t)).resize((360,225),Image.Resampling.LANCZOS)
        im.paste(cam,(1197,139))
        d=ImageDraw.Draw(im)
        write(d,(1197,661),'%.2f m'%h,24,WHITE,True,mono=True)
        write(d,(1390,661),'%.2f m/s'%vel,23,WHITE,True,mono=True)
        write(d,(1197,758),'%.1f cm'%(g*100) if g<1 else '%.2f m'%g,25,ORANGE if g<.8 else WHITE,True,mono=True)
        write(d,(1390,758),f'{past} / 8',25,TEAL,True,mono=True)
        pill(d,(46,108),('终点' if freeze else ('原速' if speed==1 else str(speed)+'×'))+'   '+hms(s),NAVY,WHITE,19)
        pill(d,(45,729),'X   %05.2f m'%x,NAVY,TEAL,22)
        if not freeze and speed==1:
            pill(d,(245,108),'第 4 棵树  ·  最近通过段',ORANGE,INK,19)
        if abs(t-m.closest)<.0001:
            pill(d,(692,726),'右后桨盘   /   最小净距 43.01 cm',NAVY,ORANGE,23)
        if freeze:
            pill(d,(638,724),'已到达   /   实际水平偏差 6.35 cm',NAVY,TEAL,22)
        d.rounded_rectangle((27,838,1573,845),3,fill='#36525e')
        now=int(28+np.clip(x,0,100)*15.44)
        d.rounded_rectangle((27,838,max(35,now),845),3,fill=TEAL)
        d.ellipse((now-6,835,now+6,848),fill=WHITE)
        return im
    def hero(self,angle=-34,elev=21):
        im=self.tint.copy()
        main=self.r.orbit(angle,elev,.735,29)
        im.paste(main,(26,88))
        d=ImageDraw.Draw(im)
        d.rounded_rectangle((1178,88,1577,794),15,fill=PANEL)
        pill(d,(1204,119),'仓库原始模型',TEAL,INK,19)
        write(d,(1203,213),'双层四旋翼',41,WHITE,True)
        write(d,(1204,270),'无机械臂版   /   下置三叶桨',21,MUTED)
        d.line((1204,315,1547,315),fill='#38505e')
        for a,y,val in [('对角轴距',355,'255.0 mm'),('单桨直径',461,'152.4 mm'),('机身高度',568,'187.4 mm')]:
            write(d,(1204,y),a,21,MUTED)
            write(d,(1204,y+46),val,31,WHITE,True,mono=True)
        d.line((1204,674,1547,674),fill='#38505e')
        write(d,(1204,710),'X25 EVO   ·   OAK-D Pro',21,TEAL,True)
        write(d,(1204,751),'Jetson Orin NX',21,TEAL,True)
        d.rectangle((0,802,W,H),fill=NAVY)
        write(d,(28,850),'01     /     机身三维展示',25,WHITE,True)
        write(d,(1572,851),'原始 SDF 装配    ·    5 个网格    ·    30 个碰撞体',22,MUTED,False,'rm')
        return im

def viewtest():
    board=Board(Render(Mission(),(W3,H3),4))
    for i,frame in enumerate([board.hero(),board.mission(63.26,1),board.mission(65.46,1,'high'),board.mission(64.35,1,'front'),board.mission(87.86,4)]):
        frame.save(OUT/('test%d.jpg'%i),quality=95)
        preview(frame,'shot'+str(i),1040)
if __name__=='__main__':
    viewtest()
