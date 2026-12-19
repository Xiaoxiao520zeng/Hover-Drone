from pathlib import Path
import math as m,csv,itertools as it
d=Path(__file__).resolve().parent.parent/'04_结果'
def write(n,cols,data):
 with (d/n).open('w',encoding='utf-8-sig',newline='') as f:
  csv.writer(f).writerows([cols.split()]+[[round(x,5) if isinstance(x,float) else x for x in r] for r in data])
# Vertical approach. Constant thrust T=mg+2N, linear spring, no damping.
write('接近碰撞敏感性.csv','有效质量kg 上升速度m每秒 等效刚度N每米 初始动能J 最大压入mm 峰值N',((M,v,k,M*v*v/2,1000*(2+m.sqrt(4+k*M*v*v))/k,2+m.sqrt(4+k*M*v*v)) for M,v,k in it.product([.16,2,2.5],[.1,.2,.3,.5],[5000,12000,30000])))
def springs():
 for a in range(-18,19):
  b=m.radians(a);c=m.cos(b);s=m.sin(b);F=[];L=[];moment=0
  for x,H in [(-16.3,25.2),(-16.3,25),(16.3,29),(16.3,29)]:
   u=x*(c-1)-9.5*s;v=H+x*s+9.5*(c-1);l=m.hypot(u,v);f=.263687*max(38-l,0)
   moment+=f*(u*(-x*s-9.5*c)+v*(x*c-9.5*s))/l;L.append(l);F.append(f)
  yield [a,*L,*F,moment,moment+1.5696*(21.21*c+29*s)]
write('四簧与重力矩.csv','俯仰度 L74mm L75mm L76mm L77mm F74N F75N F76N F77N 弹簧广义矩Nmm 含夹头重力广义矩Nmm',springs())
rows=[]
for M,arm,factor,r in it.product([2,2.5],[10,25,40],[1,2,4],[6.4,9,11.55]):
 torque=M*9.81*arm*factor
 rows.append([M,arm,factor,r,torque/1000,torque/r,torque/r/4])
write('锁扣载荷敏感性.csv','总质量kg 假设等效开爪力臂mm 假设载荷倍数 作用半径mm 扭矩Nm 单齿全承担N 四齿理想均分每齿N',rows)
write('沿枝静摩擦.csv','总质量kg 坡度度 沿枝重力N 法向重力N 无附加夹力最低静摩擦系数',((M,a,M*9.81*m.sin(m.radians(a)),M*9.81*m.cos(m.radians(a)),m.tan(m.radians(a))) for M,a in it.product([2,2.5],range(0,26))))
