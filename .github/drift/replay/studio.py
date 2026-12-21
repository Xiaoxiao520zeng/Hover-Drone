"""OpenGL offscreen renderer. Visual geometry comes from the SDF, not the collision boxes."""
import math
import time
import os
import moderngl as gl
from recorded import *

def unit(a):
    return np.asarray(a)/np.linalg.norm(a)

def tr(R=None,p=None):
    x=np.eye(4)
    if p is not None:x[:3,3]=p
    if R is not None:x[:3,:3]=R
    return x

def view(eye,at):
    z=unit(np.array(eye)-at)
    x=unit(np.cross([0,0,1],z))
    R=np.array([x,np.cross(z,x),z])
    return tr(R,-R@eye)

def persp(fov,aspect,near=.016,far=90.):
    f=1/math.tan(math.radians(fov)*.5)
    return np.array([[f/aspect,0.,0.,0.],[0.,f,0.,0.],[0.,0.,(near+far)/(near-far),2*near*far/(near-far)],[0.,0.,-1.,0.]])

def f32(a):
    return np.ascontiguousarray(a,dtype='f4').tobytes()
def mat(a):
    return f32(a.T)

def spin(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])

def camera(angle,elev,d):
    a,b=np.radians([angle,elev])
    return np.array([math.cos(b)*math.cos(a),math.cos(b)*math.sin(a),math.sin(b)])*d

def shader(ctx,vs,fs):
    return ctx.program(vertex_shader='#version 330\n'+vs,fragment_shader='#version 330\n'+fs)

mesh_vert="""
in vec3 pos,nrm,rgb;
in float shade;
uniform mat4 model, vp;
out vec3 world,N,color;
out float ao;
void main(){
    world=(model*vec4(pos,1)).xyz;
    N=mat3(model)*nrm;
    color=rgb;
    ao=shade;
    gl_Position=vp*vec4(world,1.);
}
"""
mesh_frag="""
in vec3 world,N,color;
in float ao;
out vec4 pixel;
uniform vec3 eye,key;
void main(){
    vec3 n=normalize(N), v=normalize(eye-world);
    if(dot(n,v)<-0.01) n=-n;
    vec3 l=normalize(key), back=normalize(vec3(-l.xy,.52)), h=normalize(l+v);
    float sun=max(0.,dot(n,l));
    vec3 diffuse=vec3(0.34,0.38,0.43)+vec3(.32,.34,.35)*n.z;
    diffuse+=vec3(1.03,0.92,0.80)*sun+vec3(.26,.31,.43)*max(0.,dot(n,back));
    float spec=pow(max(0.,dot(n,h)),52.)*.38;
    float edge=pow(1.-clamp(dot(n,v),0.,1.),4.);
    float blue=pow(max(0.,dot(n,normalize(back+v))),48.);
    vec3 illum=(pow(max(color,vec3(0.005)),vec3(2.15))*diffuse
          + vec3(.95,.94,.95)*spec + vec3(.24,.35,.46)*blue
          + vec3(.075,.105,.138)*edge + vec3(.0025,.003,.0035)) * clamp(ao,.10,1.);
    pixel=vec4(pow(illum,vec3(1./2.14)),1.);
}
"""
quad_vs="""
out vec2 uv;
void main(){
    uv=vec2((gl_VertexID<<1)&2,gl_VertexID&2);
    gl_Position=vec4(2.*uv-1.,0.,1.);
}
"""
floor_fs="""
in vec2 uv;
out vec4 pixel;
uniform mat4 invvp;
uniform vec3 eye,center;
uniform float base;
uniform int studio;
uniform sampler2D terrain,route;
uniform sampler2D footprint;
void main(){
    vec4 v=invvp*vec4(uv*2.-1.,.75,1.);
    vec3 d=normalize(v.xyz/v.w-eye);
    vec3 haze=vec3(.865,.908,.917);
    vec3 sky=mix(haze,vec3(.46,.68,.78),smoothstep(0.,.65,d.z));
    float s=(base-eye.z)/min(-.0001,d.z);
    vec3 w=eye+s*d;
    vec2 p=w.xy-center.xy;
    vec3 c;
    if(studio==1){
        float r=length(p);
        float disk=1.-smoothstep(.229,.23,r);
        c=mix(vec3(.827,.858,.877),vec3(.963,.976,.98),.88*exp(-2.8*r));
        float line=(1.-smoothstep(.00015,.00055,abs(r-.226)))+
                .6*(1.-smoothstep(.0001,.00065,abs(r-.234)));
        c-=.118*line;
        c-=.015*disk;
        c-=.24*texture(footprint,(p-vec2(.014,-.016))/.66+.5).r;
        c-=.18*exp(-dot(p,p)*74.);
    }else{
        vec2 tc=(w.xy+vec2(10.,12.))/vec2(132.,24.);
        c=texture(terrain,tc).rgb;
        vec3 path=texture(route,vec2((w.x+1.)/102.,.5)).rgb;
        float gap=abs(w.y-path.r)*path.g;
        float aa=clamp(fwidth(gap),.0002,.06)*.6;
        float alpha=smoothstep(.1,.9,path.b);
        c=mix(c,vec3(.04,.36,.34),alpha*(1.-smoothstep(.032-aa,.032+aa,gap)));
        c=mix(c,vec3(.32,.94,.86),alpha*(1.-smoothstep(.023-aa,.023+aa,gap)));
        c-=.17*texture(footprint,(p-vec2(.28,.34))/.72+.5).r;
        c-=.075*exp(-dot(p,p)*17.);
        c=mix(c,haze,smoothstep(3.,23.,s));
        if(d.z>=0.) c=sky;
    }
    pixel=vec4(c,1.);
}
"""
tree_vs="""
in vec3 pos,nrm,rgb;
in vec2 local;
uniform mat4 vp;
out vec3 world,N,paint;
out vec2 wh;
void main(){
    world=pos;
    N=nrm;
    wh=local;
    paint=rgb;
    gl_Position=vp*vec4(pos,1.);
}
"""
tree_fs="""
in vec3 world,N,paint;
in vec2 wh;
out vec4 pixel;
uniform vec3 eye;
uniform sampler2D bark;
void main(){
    float d=length(eye-world);
    float z=world.z+.09;
    float grain=texture(bark,wh*vec2(1.9,.49)).r-.5;
    float light=.86+.23*dot(N,normalize(vec3(-.61,-.76,.9)));
    float line=smoothstep(.0,.022,wh.x)*smoothstep(.0,.022,1.-wh.x);
    vec3 c=paint*light*(1.+.72*grain);
    if(paint.r>0.46){
        float band=1.-smoothstep(.067,.070,abs(z-1.12));
        band+=1.-smoothstep(.008,.012,abs(z-.999));
        c=mix(c,vec3(1.,.68,.21)*light,.94*band);
    }
    c*=.78+.22*line;
    c*=.62+.38*smoothstep(.0,.55,z);
    c=mix(c,vec3(.865,.908,.917),smoothstep(1.2,22.,d)*.92);
    pixel=vec4(c,1.);
}
"""
def surface(ctx,b):
    t=ctx.texture((b.shape[1],b.shape[0]),b.shape[2] if b.ndim==3 else 1,np.ascontiguousarray(b,'u1').tobytes())
    t.build_mipmaps()
    t.filter=(gl.LINEAR_MIPMAP_LINEAR,gl.LINEAR)
    return t

def field(ctx,m):
    scale=52
    h,w=24*scale,132*scale
    seed=np.random.default_rng(525)
    sub=np.zeros((h,w),np.float32)
    shadow=np.zeros((h,w),np.uint8)
    def px(p):
        return np.int32(np.round((np.array(p)+[10.,12.])*scale))
    geo=[]
    for x,y,r,z in m.trees:
        corners=np.array([[x+r,y+r],[x-r,y+r],[x-r,y-r],[x+r,y-r]])
        hull=cv2.convexHull(px(np.vstack((corners,corners+np.array([.28,.34])*(z-m.ground)))))
        cv2.fillConvexPoly(shadow,hull,1,cv2.LINE_AA)
        cv2.fillConvexPoly(sub,px(np.array([x,y])+(corners-[x,y])*1.08),1.)
        wall=np.array([.60,.32,.175]) if abs(y)<r else np.array([.30,.34,.285])*seed.uniform(.77,1.23)
        for k in range(4):
            a,b=corners[k],corners[(k+1)%4]
            normal=np.r_[unit((a+b)/2-[x,y]),0]
            face=np.array([[*a,m.ground],[*b,m.ground],[*b,z],[*a,z]])
            for i in (0,1,2,0,2,3):
                geo.append([*face[i],*normal,*wall,float(i in [1,2]),face[i,2],])
        for i in (0,1,2,0,2,3):
            geo.append([*corners[i],z,0,0,1,*wall,1.,0])
    # World-coordinate map. Same obstacles and true path; colour is for the external observer.
    b=np.zeros((h,w),np.float32)
    for n,v in ((.008,6.),(.037,5.),(.29,3.3),(1.,1.7)):
        b+=cv2.resize(seed.normal(size=(round(h*n),round(w*n))).astype('f4'),(w,h),interpolation=cv2.INTER_LINEAR)*v
    b-=cv2.GaussianBlur(shadow.astype('f4'),(0,0),2.1)*38.
    b-=cv2.GaussianBlur(sub,(0,0),10.)*68.
    b[:,::scale]+=14.
    b[::scale,:]+=14.
    ground=np.clip(b[:,:,None]+np.float32([164,182,163]),0,255).astype('u1')
    for x in range(0,101,5):
        for y in [-1.84,1.84]:
            cv2.line(ground,px([x,y-.18]),px([x,y+.18]),(225,237,219),2,cv2.LINE_AA)
    for pos in [m.p[0,:2],m.goal[:2]]:
        for radius in [.18,.48,.56]:
            cv2.circle(ground,px(pos),round(radius*scale),(250,248,212),2,cv2.LINE_AA)
    track=m.p[m.idx,:2]
    x=np.arange(10200)/100.-.995
    y=np.interp(x,np.maximum.accumulate(track[:,0]),track[:,1])
    route=ctx.texture((10200,1),3,f32(np.c_[y,1/np.hypot(1.,np.gradient(y,.01)),(x>=track[0,0])&(x<=track[-1,0])]),dtype='f4')
    route.repeat_x=False
    route.filter=(gl.LINEAR,gl.LINEAR)
    terrain=surface(ctx,ground)
    terrain.repeat_x=terrain.repeat_y=False
    a=seed.normal(size=(20,240)).astype('f4')
    b=seed.normal(size=(94,480)).astype('f4')
    bark=surface(ctx,np.clip(128+cv2.resize(a,(512,512))*47+cv2.resize(b,(512,512))*25,0,255))
    return terrain,bark,route,np.array(geo,'f4')
def occlusion(ctx,meshes,instances):
    # Cosine weighted visibility baked on the actual triangles under stratified directions.
    unitparts=[]
    for part,name,pose in instances:
        model=meshes[name]
        R=Rotation.from_euler('xyz',pose[3:]).as_matrix()
        unitparts.append(np.c_[model[:,:3]@R.T+pose[:3],model[:,3:6]@R.T])
    allv=np.array(np.vstack(unitparts),dtype='f4')
    center=np.array([0.,0.,.095])
    dep=shader(ctx,'in vec3 p; uniform mat4 m;void main(){gl_Position=m*vec4(p,1.);}','void main(){}')
    buf=ctx.buffer(f32(allv[:,:3]))
    vao=ctx.vertex_array(dep,[(buf,'3f','p')])
    n=1024
    dt=ctx.depth_texture((n,n))
    fb=ctx.framebuffer(depth_attachment=dt)
    ctx.enable(gl.DEPTH_TEST)
    fb.use()
    p,vindex=np.unique(allv.round(6),axis=0,return_inverse=True)
    vindex=vindex.ravel()
    light=np.zeros(len(p))
    wt=np.zeros(len(p))
    for i in range(32):
        t=i*2.39996323
        z=(i+.5)/16.-1
        d=np.array([math.cos(t)*np.sqrt(1-z*z),math.sin(t)*np.sqrt(1-z*z),z])
        screen=view(center+d,center)
        screen[:3] /= .28
        screen[2]*=-1
        screen[2,3]-=1/.28
        dep['m'].write(mat(screen))
        fb.clear(depth=1.)
        vao.render()
        depth=np.frombuffer(dt.read(),np.float32).reshape(n,n)
        proj=(p[:,:3]@screen[:3,:3].T+screen[:3,3])*.5+.5
        a,b=(proj[:,:2]*n).astype(np.int32).T
        if i==0:footprint=depth<.999
        visible=depth[b,a]>=proj[:,2]-.0018
        lam=np.maximum(p[:,3:6]@d,0.)
        wt+=lam
        light+=lam*visible
    aos=(.23+.77*(light/np.maximum(wt,1.e-8))**.72)[vindex]
    print('RENDER AO',len(p),np.percentile(aos,[5,50,95]))
    down=np.eye(4)
    down[:3,:3]/=.33
    down[2]*=-1
    dep['m'].write(mat(down))
    fb.clear(depth=1.)
    vao.render()
    occ=np.frombuffer(dt.read(),np.float32).reshape(n,n)<.999
    footprint=cv2.GaussianBlur(cv2.resize(occ.astype('f4'),(256,256)),(0,0),4.)
    shadow=surface(ctx,np.clip(footprint*255,0,255).astype('u1'))
    shadow.repeat_x=shadow.repeat_y=False
    for a in [fb,dt,vao,buf,dep]:a.release()
    return np.split(aos,np.cumsum([len(a) for a in unitparts[:-1]])),shadow

class Render:
    def __init__(self,m,size=(1280,720),msaa=4):
        start=time.perf_counter()
        self.m=m
        self.ctx=ctx=gl.create_standalone_context(backend='egl',require=330)
        print('GL',ctx.info['GL_RENDERER'])
        self.fc,meshes,instances=load_model()
        ambient,self.footprint=occlusion(ctx,meshes,instances)
        self.terrain,self.bark,self.route,geom=field(ctx,m)
        self.mesh=shader(ctx,mesh_vert,mesh_frag)
        self.trees=shader(ctx,tree_vs,tree_fs)
        self.ground=shader(ctx,quad_vs,floor_fs)
        self.gquad=ctx.vertex_array(self.ground,[])
        self.tb=ctx.buffer(f32(geom))
        self.tv=ctx.vertex_array(self.trees,[(self.tb,'3f 3f 3f 2f','pos','nrm','rgb','local')])
        self.parts=[]
        for (part,k,pose),ao in zip(instances,ambient):
            v=np.c_[meshes[k],ao].astype('f4')
            unique,ix=np.unique(v,axis=0,return_inverse=True)
            vb=ctx.buffer(f32(unique))
            ib=ctx.buffer(ix.astype('i4').tobytes())
            va=ctx.vertex_array(self.mesh,[(vb,'3f 3f 3f 1f','pos','nrm','rgb','shade')],index_buffer=ib)
            self.parts.append((va,vb,ib,tr(Rotation.from_euler('xyz',pose[3:]).as_matrix(),pose[:3]),0 if not part.startswith('prop') else (1 if k=='prop_a.dae' else -1)))
        self.msaa=msaa
        self.size=size
        self.target=ctx.simple_framebuffer(size,components=4,samples=msaa)
        self.rgb=ctx.simple_framebuffer(size,components=4) if msaa else self.target
        self.terrain.use(0); self.bark.use(1); self.footprint.use(2)
        self.route.use(3)
        self.ground['route']=3
        self.ground['terrain']=0
        self.trees['bark']=1
        self.ground['footprint']=2
        print('RENDER prepared',size,msaa,round(time.perf_counter()-start,3))
    def frame(self,p,B,eye,at,fov=40.,studio=False,rot=0.):
        width,height=self.size
        ctx=self.ctx
        self.target.use()
        self.target.clear(1.,1.,1.,depth=1.)
        vp=persp(fov,width/height)@view(eye,at)
        self.vp=vp
        origin=p-B@self.fc
        ctx.disable(gl.DEPTH_TEST)
        self.ground['invvp'].write(mat(np.linalg.inv(vp)))
        self.ground['eye'].value=tuple(eye)
        self.ground['center'].value=tuple(origin)
        self.ground['base'].value=0. if studio else self.m.ground
        self.ground['studio']=int(studio)
        self.gquad.render(vertices=3)
        ctx.enable(gl.DEPTH_TEST)
        if not studio:
            self.trees['vp'].write(mat(vp))
            self.trees['eye'].value=tuple(eye)
            self.tv.render()
        self.mesh['vp'].write(mat(vp))
        self.mesh['eye'].value=tuple(eye)
        self.mesh['key'].value=(.72,-.38,.86) if studio else (-.38,-.48,1.)
        M=tr(B,origin)
        for va,_,_,T,sign in self.parts:
            transform=M@T
            if sign:transform=transform@tr(spin(rot*sign))
            self.mesh['model'].write(mat(transform))
            va.render()
        if self.msaa:ctx.copy_framebuffer(self.rgb,self.target)
        return Image.frombytes('RGB',self.size,self.rgb.read(components=3,alignment=1),'raw','RGB',0,-1)

    def orbit(self,angle=-35,elev=23,dist=.74,fov=28):
        focus=np.array([0.,0.,.087])
        return self.frame(self.fc.copy(),np.eye(3),camera(angle,elev,dist)+focus,focus,fov,True)

    def follow(self,t,kind='rear',rot=0):
        p,B=self.m.pose(t)
        c=p+B@([.0,.0,.09]-self.fc)
        if kind=='rear':
            k=int(np.clip(round(t*100),0,len(self.m.t)-1))
            lateral=np.interp(p[0]-.82,np.maximum.accumulate(self.m.p[self.m.idx,0]),self.m.p[self.m.idx,1])
            eye=c+np.array([-.86,.58*(lateral-p[1]),.46])
            at=c+np.array([.18,.13*(p[1]-lateral),.015])
            fov=41.
        elif kind=='front':
            eye=c+np.array([.75,.44,.28])
            at=c+np.array([-.12,0,.015])
            fov=32.
        elif kind=='high':
            eye=c+np.array([-.83,.78,1.02])
            at=c+np.array([-.10,-.09,-.08])
            fov=35.
        else:
            eye=c+np.array([.35,.82,.27])
            at=c+np.array([.02,0,.015])
            fov=30.
        return self.frame(p,B,eye,at,fov,False,rot)

if __name__=='__main__':
    r=Render(Mission(),(1360,765),4)
    for i,func in enumerate([lambda:r.orbit(),lambda:r.orbit(143,20),lambda:r.follow(63.26),lambda:r.follow(64.15,'front'),lambda:r.follow(65.46,'high'),lambda:r.follow(65.46),lambda:r.follow(64.66,'side')]):
        t=time.perf_counter()
        img=func()
        print('RENDER frame',i,'took',time.perf_counter()-t)
        img.save(OUT/f'view{i}.jpg',quality=96)
        preview(img,'f'+str(i),840)
