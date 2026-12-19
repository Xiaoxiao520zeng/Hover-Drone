"""在本次仿真结果目录生成树林航迹及误差对照。"""
import sys,os,csv
from pathlib import Path
import numpy as np
from evaluate import evaluate
paths=[Path(s) for s in sys.argv[1:]]
base=paths[0].parent
os.environ['MPLCONFIGDIR']=str(base/'.mpl')
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size=11)
assert all((p/'trees.csv').read_bytes()==(paths[0]/'trees.csv').read_bytes() for p in paths)
trees=np.loadtxt(paths[0]/'trees.csv',delimiter=',')
fig,axes=plt.subplots(3,1,figsize=(13,9),gridspec_kw={'height_ratios':[1,1,.92]})
fig.subplots_adjust(top=.85,bottom=.115,left=.082,right=.958,hspace=.55)
ink='#1b344e'
fig.text(.05,.945,'100 米合成树林飞行   /   无 GPS 软件飞控',fontproperties=font,fontsize=20,color=ink)
fig.text(.05,.900,'目标是沿起飞时的 X 轴前进 100 米。树干按实际位置绘制，纵向与横向比例不同。每组一轮。',fontproperties=font,color='#52667a')
colors=['#047e79','#c45527']
table=[['输入','结束原因','真值X米','真值Y米','估计X米','估计Y米','水平RMSE米','水平最大误差米','终点离目标米','高度最小米','高度最大米','最小树干净距下界米','导航秒','三维轨迹跟随RMSE米','结果目录']]
for ix,p in enumerate(paths):
    m,r,f,e,t=evaluate(p)
    name={'ideal':'理想输入','batch2':'阈值 2'}[m['profile']]
    a=axes[ix]
    a.set_title('%s    实际前进 %.2f 米，横向偏移 %+.2f 米，离目标 %.2f 米'%(name,*m['truth_xyz_m'][:2],m['true_goal_xy_error_m']),loc='left',color=ink,fontproperties=font)
    a.axhline(0,ls=':',color='#788595',lw=1)
    for x,y,w,z in trees:
        if abs(y)<4.5:
            a.add_patch(Rectangle((x+.09725-w,y-.037945-w),2*w,2*w,color='#718d5d',alpha=.84))
    a.plot(r[:,0],r[:,1],color=colors[ix],lw=2,label='真值')
    a.plot(f[:,0],f[:,1],color=ink,lw=1.25,ls='--',label='OpenVINS')
    a.plot(100,0,marker='*',markersize=12,color='#b57112',label='目标')
    a.legend(prop=font,loc='upper right',framealpha=.95,ncol=3)
    a.set_ylabel('横向位置（米）',fontproperties=font)
    a.set_ylim(-4.4,4.4)
    axes[2].plot(r[:,0],e,lw=1.5,color=colors[ix],label=name)
    table.append([name,m['reason'],*np.round([*m['truth_xyz_m'][:2],*m['estimate_xy_m'],m['xy_rmse_m'],m['xy_max_m'],m['true_goal_xy_error_m'],*m['height_range_m'],m['min_tree_gap_m'],m['track_s'],m['path_rmse_m']],4),p.name])
axes[2].set_title('水平定位误差    同一采集时刻、同一飞控中心',fontproperties=font,color=ink,loc='left')
axes[2].legend(prop=font,loc='upper left',framealpha=.95,ncol=2)
axes[2].set_ylabel('水平误差（米）',fontproperties=font)
axes[2].set_xlabel('沿初始 X 轴的实际净位移（米）',fontproperties=font)
axes[2].set_ylim(bottom=0)
for a in axes:
    a.set_xlim(-1.5,103)
    a.set_xticks(np.arange(0,101,10))
    a.grid(True,color='#d7dfe5',alpha=.6)
    a.tick_params(colors='#4d6070')
    for s in a.spines.values():s.set_visible(False)
fig.text(.05,.028,'场景含 176 棵方形树干，无枝叶和风。只计导航段，降落后的漂移不计入。实际飞行轨迹由闭环仿真产生。',fontproperties=font,color='#52667a')
fig.savefig(base/'forest100.png',dpi=120)
with (base/'树林对照.csv').open('w',encoding='utf-8-sig',newline='') as stream:csv.writer(stream).writerows(table)
fig,axes=plt.subplots(2,1,figsize=(12,7),sharex=True,sharey=True)
fig.subplots_adjust(top=.85,bottom=.125,left=.08,right=.96,hspace=.39)
fig.text(.05,.936,'高度对照   /   从起飞前的各自零点开始计算',fontproperties=font,fontsize=18,color=ink)
for a,p,name in zip(axes,paths,['阈值 2','理想输入']):
    arr=np.loadtxt(p/'定位与高度.csv',delimiter=',',skiprows=1)
    a.axhline(1,color='#a3acb7',lw=1.,ls='--')
    for n,label,color in [(2,'仿真真值','#047e79'),(3,'飞控回报','#40557e'),(4,'OpenVINS','#c45527')]:
        a.plot(arr[:,1],arr[:,n],color=color,label=label,lw=1.4)
    a.set_title(name,loc='left',fontproperties=font,color=ink)
    a.set_ylabel('相对高度（米）',fontproperties=font)
    a.grid(True,color='#e0e6eb')
    a.tick_params(colors='#4d6070')
    a.set_xticks(np.arange(0,101,10))
    a.set_xlim(0,101)
    a.set_ylim(.79,1.19)
    for s in a.spines.values():s.set_visible(False)
axes[0].legend(loc='upper right',bbox_to_anchor=(1,1.23),ncol=3,prop=font,frameon=False)
axes[1].set_xlabel('沿初始 X 轴的实际净位移（米）',fontproperties=font)
fig.savefig(base/'height.png',dpi=115)
