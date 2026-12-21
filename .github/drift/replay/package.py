"""Prepare a watchable copy and a complete offline bundle from the recorded flight."""
import base64
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys

def checked(name,sha):
    p=Path(name)
    assert hashlib.sha256(p.read_bytes()).hexdigest()==sha, name
    print('CHECK input',p,p.stat().st_size)
    return p

def export_public_file(p,tag):
    b=p.read_bytes()
    s=base64.b64encode(b).decode('ascii')
    print('SIZE',tag,len(s))
    for i in range(0,len(s),12000):
        print('B64',tag,i,s[i:i+12000])
    print('CHECK public',p,len(b),hashlib.sha256(b).hexdigest(),hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest())

def viewer():
    return checked('model/Hover-Drone-3D.html','7d63d52a9f20dfa5637518c4f1d5c815050525fc918d9b881e3b96567d78e939')

def package():
    import imageio_ffmpeg as ff
    film=checked('movie/Hover-Drone-V2.mp4','8cbecf6288f60607dbed24d421c47688a8b0fdcb09888dffc3ef585c035f1f0e')
    glb=checked('model/Hover-Drone.glb','cb81b2304ea213077aa6c5333573bf3ece4d4c6f1d4e707cfd12337690d98dcb')
    bundle=Path('bundle')
    bundle.mkdir(exist_ok=True)
    for p in (film,glb,viewer(),Path(__file__).with_name('GUIDE.txt')):
        shutil.copy(p,bundle/p.name)
    manifest=''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n' for p in sorted(bundle.iterdir()) if p.name!='SHA256SUMS')
    (bundle/'SHA256SUMS').write_text(manifest)
    out=Path('flight.mp4')
    exe=ff.get_ffmpeg_exe()
    subprocess.run([exe,'-y','-hide_banner','-loglevel','error','-i',str(film),'-an','-vf','scale=1280:720:flags=lanczos','-c:v','libx264','-pix_fmt','yuv420p','-preset','medium','-crf','22','-maxrate','1460k','-bufsize','2400k','-movflags','+faststart',str(out)],check=True)
    b=out.read_bytes()
    assert 0<b.index(b'moov')<b.index(b'mdat')
    for f in (film,out):
        res=subprocess.run([exe,'-v','error','-xerror','-i',str(f),'-progress','pipe:1','-f','null','-'],capture_output=True,check=True,text=True)
        n=[int(s[6:]) for s in res.stdout.splitlines() if s.startswith('frame=')][-1]
        assert n==1040
        print('CHECK decoded',f,n)
    export_public_file(out,'video')

if __name__=='__main__':
    if sys.argv[1]=='model':
        export_public_file(viewer(),'viewer')
    elif sys.argv[1]=='movie':
        package()
    else:
        raise ValueError('model or movie')
