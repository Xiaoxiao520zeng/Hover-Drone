"""Export the complete measured track with a fixed timeline. No re-simulation."""
from cinema import *
from PIL import ImageSequence
import imageio_ffmpeg

FPS=24
class Encoder:
    def __init__(self,dst,size,rate,crf):
        self.size=size
        self.name=dst
        self.proc=subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(),'-y','-nostdin','-hide_banner','-loglevel','error',
            '-f','rawvideo','-pix_fmt','rgb24','-s','%dx%d'%size,'-r',str(rate),'-i','pipe:0',
            '-an','-c:v','libx264','-threads','3','-preset','veryfast','-crf',str(crf),'-pix_fmt','yuv420p',
            '-movflags','+faststart',str(dst)],stdin=subprocess.PIPE)
        self.n=0
    def send(self,frame):
        assert frame.size==self.size and frame.mode=='RGB'
        self.proc.stdin.write(frame.tobytes())
        self.n+=1
    def close(self):
        self.proc.stdin.close()
        assert self.proc.wait()==0
        v=cv2.VideoCapture(str(self.name))
        assert v.isOpened() and round(v.get(cv2.CAP_PROP_FRAME_COUNT))==self.n
        contact=[]
        for k in np.linspace(0,self.n-1,12).astype(int):
            v.set(cv2.CAP_PROP_POS_FRAMES,int(k))
            ok,b=v.read()
            assert ok and b.shape[:2]==self.size[::-1] and b.std()>8
            contact.append(cv2.resize(b,(360,202),interpolation=cv2.INTER_AREA))
        v.release()
        print('VIDEO',str(self.name),self.n,self.name.stat().st_size,hashlib.sha256(self.name.read_bytes()).hexdigest())
        return Image.fromarray(np.vstack([np.hstack(contact[j:j+3]) for j in range(0,12,3)])[:,:,::-1])

def portrait(board):
    im=board.mission(63.26,1,'rear',0.)
    im.save(OUT/'forest-flight.jpg',quality=93,subsampling=0,optimize=True)
    im=board.mission(board.m.closest,1,'high',0.)
    im.save(OUT/'closest-pass.jpg',quality=93,subsampling=0,optimize=True)
    im=board.hero()
    im.save(OUT/'airframe.jpg',quality=93,subsampling=0,optimize=True)

def motion(board):
    m=board.m
    movie=Encoder(OUT/'Hover-Drone-V2.mp4',(W,H),FPS,20)
    begin=time.perf_counter()
    animated=[]
    frames=[]
    def collect(im,n):
        part=im.crop((26,88,26+W3,88+H3)).resize((720,448),Image.Resampling.LANCZOS)
        animated.append(part)
    for k in range(144):
        u=k/143.
        a=-38+222.*(.4*u+.6*(3*u*u-2*u*u*u))
        im=board.hero(a,20.+4.*math.sin(u*math.pi))
        movie.send(im)
        if k%4==0:
            collect(im,k)
    print('PROGRESS turntable',time.perf_counter()-begin)
    # Closest pass at nav t=50.80 is an exact 100 Hz sample. Pause for one second there.
    lo=m.closest-4.
    hi=m.closest+2.
    blocks=[(m.start,lo,4),(lo,hi,1),(hi,m.end,4)]
    for t0,t1,speed in blocks:
        for k,t in enumerate(np.linspace(t0,t1,round((t1-t0)*FPS/speed),endpoint=False)):
            t=round(float(t),8)
            kind='rear'
            if t<20.1 or 82.8<=t<87.4 or 127.3<=t:
                kind='front'
            if 62.95<=t<64.50:
                kind='side'
            if 64.50<=t<66.8:
                kind='high'
            # SDF gives positions and starting angles, not shaft RPM. Rotation is illustrative.
            angle=movie.n*.59
            frame=board.mission(t,speed,kind,angle)
            movie.send(frame)
            frames.append(t)
            if speed==1 and k%2==0:
                collect(frame,k)
            if abs(t-m.closest)<1.e-6:
                for _ in range(FPS):movie.send(frame)
                for _ in range(9):collect(frame,k)
                print('STORY closest',t-m.start,movie.n)
            if movie.n%120==0:
                print('PROGRESS frames',movie.n,'sensor_s',round(t,2),'elapsed',round(time.perf_counter()-begin,1))
    freeze=board.mission(m.end,1,'front',movie.n*.59,True)
    frames.append(m.end)
    for _ in range(56):movie.send(freeze)
    assert min(np.diff(frames))>0 and max(np.diff(frames))<.18
    assert any(abs(t-m.closest)<1.e-6 for t in frames)
    assert frames[-1]==m.end and frames[0]==m.start
    contact=movie.close()
    preview(contact,'film',1150)
    contact.save(OUT/'overview.jpg',quality=94)
    clip=OUT/'close-pass.webp'
    animated[0].save(clip,format='WEBP',save_all=True,append_images=animated[1:],duration=83,loop=0,
                     quality=81,method=3,minimize_size=False)
    chk=Image.open(clip)
    assert chk.is_animated
    print('STATS',clip.name,chk.size,chk.n_frames,clip.stat().st_size,hashlib.sha256(clip.read_bytes()).hexdigest())
    print('DONE',round(time.perf_counter()-begin,2),'s')
    report('flightPoster',(OUT/'forest-flight.jpg').read_bytes())
    report('passPoster',(OUT/'closest-pass.jpg').read_bytes())
    report('modelPoster',(OUT/'airframe.jpg').read_bytes())
    report('motionWebp',clip.read_bytes())

if __name__=='__main__':
    r=Render(Mission(),(W3,H3),4)
    board=Board(r)
    portrait(board)
    motion(board)
