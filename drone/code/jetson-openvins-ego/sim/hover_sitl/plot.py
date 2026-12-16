"""从本次 CSV 画俯视图和轨迹跟随期间的定位误差。"""
from pathlib import Path
import sys,os
import numpy as np
p=Path(sys.argv[1])
os.environ['MPLCONFIGDIR']=str(p/'.mpl')
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Rectangle
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size=11)
def read(name):return np.loadtxt(p/(name+'.csv'),delimiter=',')
r,f,c=map(read,('reference','fc','commands'))
def trim(a):return a[(a[:,0]>=c[0,0])&(a[:,0]<=c[-1,0])]
r,f=trim(r),trim(f)
truth=np.column_stack([np.interp(f[:,0],r[:,0],q) for q in r[:,1:4].T])
err=np.linalg.norm(truth-f[:,1:4],axis=1)
plt.rcParams.update({'text.color':'#20344a','axes.edgecolor':'#bdccd8','xtick.color':'#4d6076','ytick.color':'#4d6076'})
fig,(ax,b)=plt.subplots(2,1,figsize=(9,7),gridspec_kw={'height_ratios':[2.2,1]})
for a in (ax,b):
    a.grid(True,color='#e4ebef');a.set_axisbelow(True)
    for s in ('top','right'):a.spines[s].set_visible(False)
ax.set_title('无 GPS 绕墙仿真   /   飞控中心俯视轨迹（米）',fontproperties=font,fontsize=16,loc='left',pad=14)
ax.add_patch(Rectangle((2.4,-.75),.1,1.5,color='#a8503d',label='墙体'))
ax.plot(c[:,2],c[:,3],':',color='#af861b',lw=2,label='EGO 参考点')
ax.plot(r[:,1],r[:,2],color='#086a87',lw=3,label='仿真真值')
ax.plot(f[:,1],f[:,2],'--',color='#30ae85',lw=1.9,label='视觉定位')
ax.scatter([4.6],[0],s=115,marker='*',color='#782465',label='目标',zorder=5)
ax.set_aspect('equal',adjustable='datalim')
ax.legend(prop=font,loc='upper center',bbox_to_anchor=(.5,-.1),ncol=5,frameon=False)
b.plot(f[:,0]-c[0,0],100*err,color='#086a87',lw=1.6)
b.set_title('定位与真值的三维距离（厘米）',fontproperties=font,loc='left')
b.set_xlabel('开始跟随后的时间（秒）',fontproperties=font)
b.set_ylim(bottom=0)
fig.subplots_adjust(left=.09,right=.96,top=.91,bottom=.1,hspace=.62)
fig.savefig(p/'flight.png',dpi=150)
