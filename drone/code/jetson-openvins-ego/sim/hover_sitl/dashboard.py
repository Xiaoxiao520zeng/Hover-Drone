"""离线绘制各组闭环仿真结果。每个点代表一个完整飞行回合。"""
from pathlib import Path
import os,json,sys
os.environ['MPLCONFIGDIR']=str(Path.cwd()/'.mpl')
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np
from sensor_model import PROFILES
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size=11)
data=json.loads(Path('results.json').read_text())
groups=[g for g in PROFILES if any(d['profile']==g and d['ok'] for d in data)]
labels=[PROFILES[g] for g in groups]
colors=['#26436B','#537EA7','#29807B','#58A59B','#946C3E','#BE5C35','#973F35']
fig,ax=plt.subplots(3,2,figsize=(12,11))
fig.subplots_adjust(top=.86,bottom=.10,left=.145,right=.96,wspace=.55,hspace=.44)
fig.text(.045,.944,'无 GPS 绕墙   /   传感器输入对飞行的影响',fontproperties=font,fontsize=19,color='#152f4c')
fig.text(.045,.902,'同一机身和墙面。横条为完成回合的平均值，圆点为各次结果。控制模式 '+', '.join(sorted({d.get('control','legacy') for d in data})),fontproperties=font,color='#54657b')
for a,(key,scale,title) in zip(ax.flat,[('odom_p50_ms',1,'控制时刻定位数据的帧龄（毫秒）'),('tracking_xy_rmse_m',100,'绕墙期间的水平定位误差（厘米）'),('feedback_rmse_m',100,'控制时刻的三维反馈误差（厘米）'),('flight_path_rmse_m',100,'与同时刻规划点的距离误差（厘米）'),('goal_error_m',100,'降落前到目标的实际距离（厘米）'),('min_wall_gap_m',100,'单轮最近墙距估计（厘米）')]):
    vals=[[x[key]*scale for x in data if x['profile']==g and x['ok']] for g in groups]
    lim=max(max(v) for v in vals)
    for j,v in enumerate(vals):
        a.barh(j,np.mean(v),height=.5,color=colors[j],alpha=.75)
        a.scatter(v,[j]*len(v),s=30,edgecolor='white',lw=.9,color=colors[j],zorder=4)
        a.text(max(v)+.045*lim,j,('%0.2f' if scale==100 else '%.1f')%np.mean(v),va='center',color=colors[j],weight='bold',size=11)
    a.set_yticks(range(len(groups)));a.set_yticklabels(labels,fontproperties=font,color='#34485c')
    a.set_ylim(len(groups)-.5,-.5);a.set_xlim(0,max(.01,lim*1.28));a.xaxis.grid(True,color='#e4eaf0')
    a.tick_params(axis='x',labelsize=9,colors='#75849a',length=0)
    a.tick_params(axis='y',length=0,pad=7)
    for sp in a.spines.values():sp.set_visible(False)
    a.set_axisbelow(True)
    a.set_title(title,fontproperties=font,fontsize=12,loc='left',pad=10,color='#203751')
fig.text(.045,.045,'数据年龄取每轮中位数，定位和跟随误差取每轮均方根。输入来自合成传感器，机身真值只用于评估和成像。',fontproperties=font,fontsize=10,color='#58697b')
fig.savefig('comparison.png',dpi=115)
