"""Causal point-to-plane odometry on sparse rectified range images.

The only inputs are the current measured depth and interpolated odometry of
the depth camera. This module has no access to the scene, goal, or simulator.
"""
import numpy as np
from scipy.spatial.transform import Rotation

def yaw_matrix(angle):
    c,s = np.cos(angle),np.sin(angle)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])

def perturb(r):
    a,b,c = r
    k = np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]])
    return np.eye(3)+k+.5*(k@k)

class Registration:
    def __init__(self, intrinsics, step=8, interval=.2, strength=1., angular=1., iterations=3, planar=True, lock=True, heading=0.,hold=True):
        self.fx,self.fy,self.cx,self.cy = intrinsics
        self.step = step
        self.interval = interval
        self.iterations = iterations
        self.axis = self.height = self.floor = None
        self.use_lines=heading
        self.hold=hold
        self.key = None
        self.lock = lock
        self.planar = planar
        self.angle = 0.
        self.R = np.eye(3)
        self.b = np.zeros(3)
        self.last_time = -np.inf
        self.trace = []
        # Relative odometry prediction, with stronger regularization for rotation.
        self.reg = np.diag([.5*strength]*3+[25.,25.,100.*angular])
        self.rays = None

    def cloud(self, depth):
        h,w = depth.shape
        if self.rays is None or self.rays.shape[:2] != (h,w):
            v,u = np.mgrid[:h,:w]
            self.rays = np.stack([(u*self.step-self.cx)/self.fx,(v*self.step-self.cy)/self.fy,np.ones_like(u)],axis=-1)
        valid = np.isfinite(depth) & (depth>.12) & (depth<=8.)
        z = np.where(valid,depth,0.)
        points = self.rays * z[:,:,None]
        dx = points[1:-1,2:]-points[1:-1,:-2]
        dy = points[2:,1:-1]-points[:-2,1:-1]
        norm = np.cross(dx,dy)
        length = np.linalg.norm(norm,axis=2)
        dz = .035+.05*z[1:-1,1:-1]
        keep = (length>1e-7)&valid[1:-1,1:-1]
        for other in [z[1:-1,2:],z[1:-1,:-2],z[2:,1:-1],z[:-2,1:-1]]:
            keep &= (other>0)&(abs(other-z[1:-1,1:-1])<dz)
        # On a single plane inverse depth is affine in the pixel coordinates.
        if self.planar:
            for a,b in [(z[1:-1,2:],z[1:-1,:-2]),(z[2:,1:-1],z[:-2,1:-1])]:
                keep &= abs(2*a*b/np.maximum(.0001,a+b)-z[1:-1,1:-1])<.00105
        normals = np.zeros_like(points)
        normals[1:-1,1:-1] = np.where(keep[:,:,None],norm/np.maximum(length[:,:,None],1e-10),0.)
        return points,normals,points[valid]

    def stabilize(self,P,N,R):
        # Fit the dominant near-horizontal plane in camera-centred coordinates.
        z=N@R[2]
        flat=P[np.abs(z)>.995]@R.T
        self.height=None
        tilt=np.eye(3)
        if len(flat)>=60:
            med=np.median(flat[:,2])
            pts=flat[abs(flat[:,2]-med)<.05]
            if len(pts)>=60:
                x,y,v=pts.T
                A=np.column_stack((x,y,np.ones(len(x))))
                H=A.T@A
                if np.linalg.cond(H)<2e5:
                    a,b,d=np.linalg.solve(H,A.T@v)
                    if np.hypot(a,b)<.024 and np.std(v-A@[a,b,d])<.002:
                        tilt=Rotation.from_rotvec([-b,a,0.]).as_matrix()
                        self.height=-d/np.sqrt(1.+a*a+b*b)
        # Optional local orientation from a coherent family of vertical planes.
        # Record the first reliable direction without fixing it to the global axes.
        adj=0.
        if self.use_lines:
            wall=N[(np.abs(z)<.025)&(np.sum(N*N,axis=2)>.9)]@(tilt@R).T
            if len(wall)>=30:
                vals=(wall[:,0]+1j*wall[:,1])**4
                center=vals.mean()
                if abs(center)>.997:
                    angle=np.angle(center)*.25
                    if self.axis is None:
                        self.axis=angle
                    err=np.angle(np.exp(4j*(self.axis-angle)))*.25
                    if abs(err)<.015:
                        adj=np.clip(self.use_lines*err,-.001,.001)
        return yaw_matrix(adj)@tilt,adj

    def correct(self, pose, attitude):
        return self.R@pose+self.b,self.R@attitude

    def add(self,t,position,orientation,depth):
        if not np.isfinite(t) or t<=self.last_time:
            return False
        self.last_time = t
        if self.key is not None and t-self.key[0] < self.interval-1e-6:
            return False
        pts,normals,src = self.cloud(depth)
        if len(src)<100:
            return False
        p,R = self.correct(position,orientation)
        D,adj=self.stabilize(pts,normals,R)
        R=D@R
        self.angle+=adj
        self.R=D@self.R
        delta = np.zeros(6)
        count = 0
        ok = False
        if self.key is not None and t-self.key[0] <= max(.6,1.5*self.interval):
            _,prev,axes,cloud,n = self.key
            h,w = cloud.shape[:2]
            for _ in range(self.iterations):
                rays = src@(perturb(delta[3:])@R).T
                projection = (rays+(p+delta[:3]-prev))@axes
                z = projection[:,2]
                scale = 1./(self.step*np.maximum(.05,z))
                u = np.rint((self.fx*projection[:,0]+self.cx*z)*scale).astype(int)
                v = np.rint((self.fy*projection[:,1]+self.cy*z)*scale).astype(int)
                idx = np.flatnonzero((z>.1)&(u>0)&(u<w-1)&(v>0)&(v<h-1))
                row,col = v[idx],u[idx]
                normal = n[row,col]
                diff = projection[idx] - cloud[row,col]
                e = np.einsum('ij,ij->i',normal,diff)
                usable = (abs(e)<.06)&(abs(diff[:,2])<.16)&(np.sum(normal*normal,axis=1)>.9)
                count = int(usable.sum())
                if count<60:
                    break
                N = normal[usable]@axes.T
                J = np.column_stack((N,np.cross(rays[idx[usable]],N)))
                residual = e[usable]
                weights = 1./(1.+(residual/.006)**2)**2
                WJ = J.T*weights
                if self.lock:
                    delta[:3] = np.linalg.solve(WJ[:3]@N+self.reg[:3,:3], WJ[:3]@(N@delta[:3]-residual))
                else:
                    delta = np.linalg.solve(WJ@J+self.reg, WJ@(J@delta-residual))
            else:
                ok = np.isfinite(delta).all() and np.linalg.norm(delta[:3])<=.08 and np.linalg.norm(delta[3:])<=.02
        if ok:
            p+=delta[:3]
        if self.hold and self.height is not None:
            if self.floor is None:
                self.floor=p[2]-self.height
            if abs(p[2]-self.height-self.floor)<.08:
                p[2]=self.floor+self.height
        self.b = p-self.R@position
        x,A = self.correct(position,orientation)
        self.key = t,x,A,pts,normals
        self.trace.append([t,count,int(ok),*delta,self.angle,*self.b])
        return ok
