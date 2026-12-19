const fs=require('fs'),load=n=>{let b=fs.readFileSync('work/'+n+'.bin');return new Float32Array(b.buffer,b.byteOffset,b.length/4)}
let machine=load('rig'+(process.argv[9]||14)),j=+process.argv[2],tree=load('branch'+process.argv[3]),W=1120,H=720,N=2000,density=4
let bottom=new Float32Array(N*N).fill(1e6),top=new Float32Array(N*N).fill(-1e6),obj=new Float32Array(9),depth=new Float32Array(W*H),pixels=Buffer.alloc(W*H*4),hit=-1e6,pad=-1e6,z0=0,stop=0,contact=false
const C=Math.cos,S=Math.sin,R=Math.PI/180
let tilt=Math.sign(j)*Math.min(Math.abs(j),+(process.argv[4]||18)),c1=C(tilt*R),s1=S(tilt*R),c2=C(j*R),s2=S(j*R),first=0
let body=+(process.argv[5]||0),ca0=C(body*R),sa0=S(body*R),off=-71*S((tilt+body)*R)
let yaw=+process.argv[5]*R,err=+process.argv[6]*R,dy=+process.argv[7],cy=C(yaw),sy=S(yaw),ce=C(err),se=S(err);body=0;ca0=1;sa0=0;off=0
let cut=false,xc=0;function pass(data,mode,angle=0,h=0,az=0,el=0,size=1,center=0,lift=0){
let A=C(az),B=S(az),E=C(el),F=S(el),K=H/size,co=C(angle*R),si=S(angle*R),ca=C(lift*Math.PI),sa=S(lift*Math.PI),ww=mode?N:W,hh=mode?N:H
for(let i=0;i<data.length;i+=13){
let g=data[i+12],moving=Math.abs(g)==2
if(mode>=3&&!moving)continue

if(mode==1&&g==9||mode==2&&(g==10||g==11))continue
for(let k=0;k<9;k+=3){
let x=data[i+k],y=data[i+k+1],z=data[i+k+2]
if(moving||Math.abs(g)==1){
 let sign=Math.sign(g),a=y-10*sign,b=z-19.55;y=10*sign+co*a+sign*si*b;z=19.55-sign*si*a+co*b
}else if(g==3)x+=lift
else if(g==4){let a=x-54.5,b=z-25.5;x=54.5+ca*a-sa*b;z=25.5+sa*a+ca*b}
else if(g==5)x+=lift*Math.min(1,Math.max(0,(65.25-x)/12))
if(g==8||g==9){x+=0;let X=x*c2-z*s2+off;z=x*s2+z*c2+h;x=(X-off)*ce-y*se+off-dy*se;y=(X-off)*se+y*ce+dy*ce}
else if(g!=10&&g!=12){let coef=g==11?Math.max(0,Math.min(1,(z+29.5-(x<0&&process.argv[9]>=13?(y<0?3.8:4):0))/(29-(x<0&&process.argv[9]>=13?(y<0?3.8:4):0)))):1,X=x*c1-(z+10)*s1,Z=x*s1+(z+10)*c1-10;x+=coef*(X-x);z+=coef*(Z-z)}
if(g==12){let X=x*cy+y*sy;y=-x*sy+y*cy;x=X}if(g!=8&&g!=9){let X=x*ca0-(z+10)*sa0;z=x*sa0+(z+10)*ca0-10;x=X}
if(mode){obj[k]=N/2+x*density;obj[k+1]=N/2+y*density;obj[k+2]=z}
else{z-=center;obj[k]=W/2+K*(-B*(x-xc)+A*y);obj[k+1]=H/2-K*(E*z-F*(A*x+B*y));obj[k+2]=K*(E*(A*x+B*y)+F*z)}
}
let x=obj[0],y=obj[1],z=obj[2],ax=obj[3]-x,ay=obj[4]-y,az0=obj[5]-z,bx=obj[6]-x,by=obj[7]-y,bz=obj[8]-z,det=ax*by-ay*bx
if(Math.abs(det)<1e-8)continue
let x0=Math.max(0,Math.floor(Math.min(x,x+ax,x+bx))),x1=Math.min(ww-1,Math.ceil(Math.max(x,x+ax,x+bx))),y0=Math.max(0,Math.floor(Math.min(y,y+ay,y+by))),y1=Math.min(hh-1,Math.ceil(Math.max(y,y+ay,y+by)))
if(x0>x1||y0>y1)continue
let nx=ay*bz-az0*by,ny=az0*bx-ax*bz,l=.54+.54*Math.max(0,Math.sign(det)*(-.32*nx+.78*ny+.52*det)/Math.sqrt(nx*nx+ny*ny+det*det))
for(let v=y0;v<=y1;v++)for(let u=x0;u<=x1;u++){
let dx=u+.5-x,dy=v+.5-y,a=(dx*by-dy*bx)/det,b=(ax*dy-ay*dx)/det
if(a<0||b<0||a+b>1)continue
let q=v*ww+u,t=z+az0*a+bz*b
if(mode==1){bottom[q]=Math.min(bottom[q],t);top[q]=Math.max(top[q],t)}
else if(mode==2){if(g==6){if(t-bottom[q]>pad){pad=t-bottom[q];pp=[(u+.5-1000)/4,(v+.5-1000)/4,t]}}else if(t-bottom[q]>hit){hit=t-bottom[q];first=g;pt=[(u+.5-1000)/4,(v+.5-1000)/4,t,i/13,...data.slice(i,i+9)]}}
else if(mode==4){if(t>=top[q]+z0-.01&&top[q]>-1e4)gap=Math.min(gap,t-top[q]-z0)}else if(mode==3){if(t>bottom[q]+z0+.01&&t<top[q]+z0-.01){contact=true;return}}
else if(t>depth[q]&&(!cut||t<=K*6.1)){depth[q]=t;let f=g==8?l*(1+.052*Math.sin(125.4*u+16.1*v)*Math.cos(71.1*v)):l;for(let k=0;k<3;k++)pixels[q*4+k]=Math.min(255,data[i+9+k]*f);pixels[q*4+3]=255}
}
}}

let pt,pp;function orient(b){tilt=b;c1=C(b*R);s1=S(b*R)}
function check(b){
 orient(b);hit=pad=-1e6;pass(machine,2,50);z0=Math.max(hit,pad);return [b,z0,pad-hit,first,pt.slice(0,3)]
}


let gap=1e6,cur=null,cache={},F=+process.argv[8]||2
function energy(b){let r=b*R,tot=1.5696*(-21.21*S(r)+29*(C(r)-1))
for(let [x,L] of [[-16.3,25.2],[-16.3,25],[16.3,29],[16.3,29]]){
 let l=Math.hypot(x*(C(r)-1)-9.5*S(r),L+x*S(r)+9.5*(C(r)-1));tot+=.263687/2*(38-l)**2}
return tot}
function set(y){if(cur===y)return;cur=y;cy=C(y*R);sy=S(y*R);ce=C(err-y*R);se=S(err-y*R);bottom.fill(1e6);top.fill(-1e6);pass(tree,1)}
function test(y,b){let key=y+','+b;if(cache[key])return cache[key];set(y);let v=check(b);return cache[key]=[y,b,v[1],v[2],F*v[1]+energy(b)]}
let path=[test(0,0)]
for(let i=0;i<65&&path.at(-1)[3]<0;i++){
 let [y,b,h,d,E]=path.at(-1),next=null,best=0
 for(let [u,v] of [[1,0],[-1,0],[0,1],[0,-1],[1,1],[-1,1],[1,-1],[-1,-1],[.5,0],[-.5,0],[0,.5],[0,-.5],[.5,.5],[-.5,.5],[.5,-.5],[-.5,-.5]]){
 if(Math.abs(b+v)>18||Math.abs(y+u)>45)continue
 let r=test(y+u,b+v),score=(r[4]-E+8*R*Math.abs(u))/Math.hypot(u,v)
 if(r[2]<=h+.0005&&score<best){best=score;next=r}}
 if(!next)break;path.push(next)
}
let [y,b,h,d]=path.at(-1);set(y);orient(b);z0=h;stop=50
if(d>=0){stop=0;for(let a=50;a>=0;a-=.5){pass(machine,3,a);if(contact){stop=a+.5;break}}if(!stop)pass(machine,4,0)}
console.log(JSON.stringify({path,stop,gap,part:first,pt,pp}))
