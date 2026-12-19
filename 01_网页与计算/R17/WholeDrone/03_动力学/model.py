# Python 3.10+ standard library. SI units. Local, offline.
from math import *
from pathlib import Path
import csv,json
D=Path(__file__).resolve().parent
OUT=D.parent/'04_结果'
OUT.mkdir(exist_ok=True)
P=json.loads((D/'parameters.json').read_text('utf-8-sig'))
def add(a,b):return tuple(x+y for x,y in zip(a,b))
def mul(a,s):return tuple(x*s for x in a)
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def cross(a,b):
 x,y,z=a;u,v,w=b
 return y*w-z*v,z*u-x*w,x*v-y*u
def norm(a):return sqrt(dot(a,a))
def rot(q,a):
 t=mul(cross(q[1:],a),2)
 return add(a,add(mul(t,q[0]),cross(q[1:],t)))
def advance(q,w,h):
 u=q[1:];dq=(-dot(u,w),*add(mul(w,q[0]),cross(u,w)))
 q=add(q,mul(dq,h/2));return mul(q,1/norm(q))
zero=(0.,0.,0.)
def run(c,h):
 name,m,slope,yaw,gap,mu,wind,offset,k,v0,mode=c
 A,B=radians(slope),radians(yaw);axis=(cos(A)*cos(B),cos(A)*sin(B),sin(A))
 J=tuple(i*m/2.5 for i in P['inertia_at_2_5kg']);g=9.81
 r=(-offset/1000,0,P['lever_m']);x=mul(r,-1);v=(0,0,v0);q=(1,0,0,0);w=zero
 L=P['motor_half_spacing_m'];peak=0;fall=0;slip=0;tilt=0;moment=0;trace=[];peakT=0
 for i in range(round(P['duration_s']/h)+1):
  t=i*h;arm=rot(q,r);point=add(x,arm);vel=add(v,rot(q,cross(w,r)))
  along=dot(point,axis);u=add(point,mul(axis,-along));rad=norm(u)
  normal=mul(u,1/max(rad,1e-12));delta=rad-gap/1000
  N=max(0,k*delta+P['damping_Ns_m']*dot(normal,vel)) if delta>0 else 0.
  ft=-max(-mu*N,min(mu*N,P['tangent_Ns_m']*dot(axis,vel)))
  F=add(mul(normal,-N),mul(axis,ft));windF=(0,0,0)
  rel=add((0,wind,0),mul(v,-1));windF=mul(rel,.5*1.225*P['CdA_m2']*norm(rel))
  # Integrated body-rate damping and attitude correction while powered.
  power=1 if mode=='hover' else 0 if mode=='cut' else max(0,1-t/P['ramp_s'])
  T=m*g/4
  motors=[];torque=zero
  for sx,sy in [(1,1),(-1,1),(-1,-1),(1,-1)]:
   dx=sx*L-offset/1000;dy=sy*L
   tx,ty,tz=[-P['kp']*2*q[j+1]-P['kd']*w[j] for j in range(3)]
   f=power*min(P['max_motor_N'],max(0,T+(sy*tx-sx*ty)/(4*L)+sx*sy*tz/(4*P['yaw_lever_m'])))
   motors.append(f);torque=add(torque,(dy*f,-dx*f,sx*sy*P['yaw_lever_m']*f))
  total=add(add(add(F,windF),rot(q,(0,0,sum(motors)))),(0,0,-m*g))
  inv=(q[0],-q[1],-q[2],-q[3])
  tau=add(add(torque,cross(r,rot(inv,F))),cross((0,0,P['wind_arm_m']),rot(inv,windF)))
  tau=add(tau,mul(w,-P['rot_damping']))
  gyro=cross(w,tuple(a*b for a,b in zip(J,w)))
  angle=degrees(acos(max(-1,min(1,rot(q,(0,0,1))[2]))))
  peak=max(peak,norm(F));peakT=max(peakT,max(motors));fall=max(fall,-point[2]);slip=max(slip,abs(along));tilt=max(tilt,angle);moment=max(moment,norm(cross(arm,F)))
  if i%round(.01/h)==0:trace.append([round(y,6) for y in (t,*x,*v,*q,*w,*point,along,norm(F),angle,*motors)])
  v=add(v,mul(total,h/m));x=add(x,mul(v,h));w=add(w,tuple(h*(a-b)/j for a,b,j in zip(tau,gyro,J)));q=advance(q,w,h)
  if abs(along)>P['end_m']:break
 return [name,round(t,4),round(peak,3),round(fall*1000,3),round(slip*1000,3),round(tilt,3),round(moment,4),round(peakT,3),'越界停止' if abs(along)>P['end_m'] else '完成时间窗'],trace
def save(n,head,rows):
 with (OUT/n).open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows([head]+rows)
if __name__=='__main__':
 cases=P['cases'];summary=[];rows=[];check=[];js=[]
 for c in cases:
  coarse,_=run(c,.001);r,tr=run(c,.0005);summary.append(r);rows.extend([[r[0]]+a for a in tr])
  check.append([r[0],coarse[2],r[2],round(abs(coarse[2]-r[2]),3),coarse[4],r[4]])
  js.append([c,r,tr[::2]])
 save('整机工况.csv',['案例','结束秒','峰值合力N','接点最大下沉mm','最大沿枝位移mm','最大倾角度','接点力对重心峰值矩Nm','单电机最大推力N','状态'],summary)
 save('六自由度时序.csv',['案例','秒','X米','Y米','Z米','Vx','Vy','Vz','qw','qx','qy','qz','wx','wy','wz','接点X','接点Y','接点Z','沿枝米','合力N','倾角度','T1','T2','T3','T4'],rows)
 save('步长对照.csv',['工况','1ms峰值N','0.5ms峰值N','差值N','1ms滑移mm','0.5ms滑移mm'],check)
 (OUT/'traces.js').write_text('window.runs='+json.dumps(js,ensure_ascii=False),encoding='utf8')
 assert summary[0][2]==0 and summary[0][5]==0 and max(abs(a[3]+P['lever_m']) for a in js[0][2])<1e-6
 assert all(isfinite(x) for row in rows for x in row[1:])
 print(*summary,sep='\n')
