"""Package an offline static model viewer and a Y-up, metric GLB from the very same SDF."""
import gzip,struct
from studio import *

def collision_mesh():
    v,l=[],[]
    link=ET.parse(ASSET/'model.sdf').find('model/link')
    for c in link.findall('collision'):
        xyz=vec(c.findtext('pose'))
        assert not xyz[3:].any()
        b=c.findtext('geometry/box/size')
        sweep=c.get('name').startswith('sweep_')
        if b:
            a,b,h=vec(b)*.5
            points=np.array([[a,b],[a,-b],[-a,-b],[-a,b]])
        else:
            radius=float(c.findtext('geometry/cylinder/radius'))
            h=float(c.findtext('geometry/cylinder/length'))*.5
            theta=2*np.pi*np.arange(72)/72
            points=radius*np.stack([np.cos(theta),np.sin(theta)],axis=1)
        lo=xyz[:3]+np.c_[points,np.full(len(points),-h)]
        hi=xyz[:3]+np.c_[points,np.full(len(points),h)]
        col=[.95,.43,.11] if sweep else [.03,.57,.58]
        for i in range(len(lo)):
            j=(i+1)%len(lo)
            for q in [lo[i],lo[j],hi[j],lo[i],hi[j],hi[i],lo[i],lo[j],xyz[:3]-[0,0,h],hi[j],hi[i],xyz[:3]+[0,0,h]]:
                v.append([*q,*col])
            for q in [lo[i],lo[j],hi[i],hi[j]]:
                l.append([*q,*col])
            if i%(len(lo)//4)==0:
                for q in [lo[i],hi[i]]:l.append([*q,*col])
    return np.array(v,'f4'),np.array(l,'f4')

def export():
    fc,src,parts=load_model()
    ambient,_=occlusion(gl.create_standalone_context(backend='egl',require=330),src,parts)
    data=bytearray()
    meta=[]
    model=bytearray()
    g={'asset':dict(version='2.0',generator='Hover-Drone · SDF visual mesh export'),
       'scenes':[{'nodes':[0]}],'scene':0,'nodes':[{'name':'hover_drone_no_arm','children':[]}],
       'meshes':[],'materials':[{'name':'CAD diffuse','doubleSided':True,'pbrMetallicRoughness':{'baseColorFactor':[1,1,1,1],'metallicFactor':.1,'roughnessFactor':.57}}],
       'buffers':[],'bufferViews':[],'accessors':[]}
    def accessor(a,ty,integer=False):
        assert len(model)%4==0
        a=a.astype('<u4' if integer else '<f4')
        b=a.tobytes()
        g['bufferViews'].append(dict(buffer=0,byteOffset=len(model),byteLength=len(b),target=34963 if integer else 34962))
        model.extend(b)
        desc=dict(bufferView=len(g['bufferViews'])-1,componentType=5125 if integer else 5126,
                  count=len(a),type=ty)
        if ty=='VEC3':
            desc.update(min=a.min(0).tolist(),max=a.max(0).tolist())
        g['accessors'].append(desc)
        return len(g['accessors'])-1
    for (part,k,pose),ao in zip(parts,ambient):
        a=src[k]
        R=Rotation.from_euler('xyz',pose[3:]).as_matrix()
        V=a[:,:3]@R.T+pose[:3]
        N=a[:,3:6]@R.T
        N/=np.maximum(np.linalg.norm(N,axis=1)[:,None],1.e-7)
        assert np.all(abs(np.linalg.norm(N,axis=1)-1)<1.e-5)
        v,ix=np.unique(np.c_[V,N,a[:,6:9],ao].astype('f4'),axis=0,return_inverse=True)
        ix=ix.astype('u4').ravel()
        assert np.allclose(v[ix,:3],V,atol=1.e-7)
        meta.append([part,len(data),len(v),len(ix)])
        data.extend(f32(v));data.extend(ix.tobytes())
        rgb=np.where(v[:,6:9]<=.04045,v[:,6:9]/12.92,((v[:,6:9]+.055)/1.055)**2.4)
        attrs={'POSITION':accessor(v[:,[1,2,0]],'VEC3'),'NORMAL':accessor(v[:,[4,5,3]],'VEC3'),
               'COLOR_0':accessor(rgb,'VEC3')}
        g['meshes'].append(dict(name=part,primitives=[dict(attributes=attrs,material=0,indices=accessor(ix,'SCALAR',True))]))
        g['nodes'][0]['children'].append(len(g['nodes']))
        g['nodes'].append(dict(name=part,mesh=len(g['meshes'])-1))
    g['buffers']=[{'byteLength':len(model)}]
    js=json.dumps(g,separators=(',',':')).encode()
    js+=b' '*(-len(js)%4)
    blob=struct.pack('<4sIIII',b'glTF',2,28+len(js)+len(model),len(js),0x4e4f534a)+js+struct.pack('<II',len(model),0x004e4942)+model
    assert len(blob)==struct.unpack_from('<I',blob,8)[0]
    out=OUT/'Hover-Drone.glb'
    out.write_bytes(blob)
    for j,p in enumerate(collision_mesh()):
        meta.append(['surfaces' if j==0 else 'outlines',len(data),len(p),0]);data.extend(f32(p))
    viewer=Path(__file__).with_name('viewer.html').read_text()
    payload=base64.b64encode(gzip.compress(bytes(data),compresslevel=7,mtime=0)).decode()
    viewer=viewer.replace('__BUFFER__',payload).replace('__MESHES__',json.dumps(meta))
    (OUT/'Hover-Drone-3D.html').write_text(viewer)
    print('EXPORT frames',meta)
    print('EXPORT bytes',len(blob),len(viewer))
    print('EXPORT hash',hashlib.sha256(blob).hexdigest(),hashlib.sha256(viewer.encode()).hexdigest())
if __name__=='__main__':export()
