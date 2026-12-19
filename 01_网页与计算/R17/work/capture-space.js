/* R14 sampled quasi-static capture model. Frame origin is the main clamp model origin. */
function makeSolver(data) {
  const radians = Math.PI / 180;
  const {upper, trigger, fixed, jaws} = data;
  const poses = new Map();
  function pitchPoints(points, cs, sn) {
    const dest = new Float32Array(points.length);
    for (let i=0; i<points.length; i+=3) {
      const x=points[i], y=points[i+1], z=points[i+2]+10;
      dest[i]=x*cs-z*sn; dest[i+1]=y; dest[i+2]=x*sn+z*cs-10;
    }
    return dest;
  }
  function pitchPose(pitch) {
    if (poses.has(pitch)) return poses.get(pitch);
    const cs=Math.cos(pitch*radians), sn=Math.sin(pitch*radians);
    const lengths=[[-16.3,25.2],[-16.3,25],[16.3,29],[16.3,29]].map(([x,L])=>Math.hypot(x*(cs-1)-9.5*sn,L+x*sn+9.5*(cs-1)));
    const energy=1.5696*(-21.21*sn+29*(cs-1))+
        lengths.reduce((e,L)=>e+.263687/2*(Math.max(0,38-L))**2,0);
    const pose={upper:pitchPoints(upper,cs,sn),trigger:pitchPoints(trigger,cs,sn),cs,sn,lengths,energy};
    poses.set(pitch,pose);
    return pose;
  }
  function lineParameters(pitch,yaw) {
    return {c:Math.cos(yaw*radians),s:Math.sin(yaw*radians),
            cp:Math.cos(pitch*radians),sp:Math.sin(pitch*radians)};
  }
  function contactHeight(points,line,offset,radius) {
    const {c,s,cp,sp}=line;
    const slope=sp/cp, invCos=1/cp, squared=radius*radius;
    let limit=-1e5;
    for (let i=0;i<points.length;i+=3) {
      const x=points[i], y=points[i+1];
      const across=y*c-x*s-offset, rad2=squared-across*across;
      if (rad2<0) continue;
      const hz=points[i+2]-slope*(c*x+s*y)+invCos*Math.sqrt(rad2);
      if (hz>limit) limit=hz;
    }
    return limit;
  }
  function edgeDistanceSquared(ax,ay,bx,by) {
    const dx=bx-ax,dy=by-ay,dd=dx*dx+dy*dy;
    if(dd<1e-15)return ax*ax+ay*ay;
    const u=Math.max(0,Math.min(1,-(ax*dx+ay*dy)/dd));
    const x=ax+u*dx,y=ay+u*dy;
    return x*x+y*y;
  }
  function jawDistance(angle,pose,line,offset,height,stopRadius) {
    const v=new Float64Array(6);
    const cs=Math.cos(angle*radians), sn=Math.sin(angle*radians);
    const {c,s,cp,sp}=line;
    let min=1e10;
    const isPath=Number.isFinite(stopRadius), cut2=stopRadius*stopRadius;
    for (let i=0;i<jaws.length;i+=10) {
      const sign=jaws[i+9];
      for(let k=0;k<3;k++){
        const x0=jaws[i+3*k],y0=jaws[i+3*k+1]-10*sign,z0=jaws[i+3*k+2]-19.55;
        const y=10*sign+y0*cs+sign*z0*sn;
        const z=29.55-sign*y0*sn+z0*cs;
        const x=x0*pose.cs-z*pose.sn, hz=x0*pose.sn+z*pose.cs-10;
        v[2*k]=y*c-x*s-offset;
        v[2*k+1]=cp*(hz-height)-sp*(x*c+y*s);
      }
      const ax=v[0],ay=v[1],bx=v[2],by=v[3],cx=v[4],cy=v[5];
      if (isPath && (Math.min(ax,bx,cx)>stopRadius || Math.max(ax,bx,cx)<-stopRadius ||
          Math.min(ay,by,cy)>stopRadius || Math.max(ay,by,cy)<-stopRadius)) continue;
      const d1=ax*by-ay*bx,d2=bx*cy-by*cx,d3=cx*ay-cy*ax;
      let squared;
      if(Math.abs(d1+d2+d3)>1e-10 && ((d1>=0&&d2>=0&&d3>=0)||(d1<=0&&d2<=0&&d3<=0))) squared=0;
      else squared=Math.min(edgeDistanceSquared(ax,ay,bx,by),edgeDistanceSquared(bx,by,cx,cy),edgeDistanceSquared(cx,cy,ax,ay));
      if (squared<min) min=squared;
      if (isPath&&min<cut2) return Math.sqrt(min);
    }
    return Math.sqrt(min);
  }
  return function solve(diameter,offset,pitch,yaw,options={}) {
    const {force=2,bearing=8,stroke=0,precision=1,trace=false}=options;
    const radius=diameter/2;
    const worldLine=lineParameters(pitch,yaw);
    const fixedObstruction=contactHeight(fixed,worldLine,offset,radius);
    const cache=new Map();
    function evalPose(rotation,tilt) {
      const key=rotation+','+tilt;
      if (cache.has(key))return cache.get(key);
      const pose=pitchPose(tilt),line=lineParameters(pitch,yaw-rotation);
      const pad=contactHeight(pose.trigger,line,offset,radius);
      const solid=Math.max(fixedObstruction,contactHeight(pose.upper,line,offset,radius));
      const record={rotation,tilt,height:Math.max(pad,solid),margin:pad-solid,energy:force*Math.max(pad,solid)+pose.energy};
      cache.set(key,record);
      return record;
    }
    let now=evalPose(0,0);
    const initial=now, path=[now];
    const moves=[[1,0],[-1,0],[0,1],[0,-1],[1,1],[-1,1],[1,-1],[-1,-1]];
    for(let k=0;k<95&&now.margin<stroke;k++){
      let best=0, candidate=null;
      for(const step of [precision,precision/2]){
        for(const [uy,ub] of moves){
          const y=now.rotation+uy*step,b=now.tilt+ub*step;
          if(Math.abs(y)>45||Math.abs(b)>18) continue;
          const next=evalPose(y,b);
          const cost=(next.energy-now.energy+bearing*Math.abs(uy*step)*radians)/Math.hypot(uy*step,ub*step);
          if(next.height<=now.height+.001&&cost<best){best=cost;candidate=next;}
        }
        if(candidate)break;
      }
      if(!candidate)break;
      now=candidate;path.push(now);
    }
    const pose=pitchPose(now.tilt);
    const output={diameter,offset,pitch,yaw,initial,final:now,lengths:pose.lengths,angle:50,status:'trigger'};
    if(trace)output.path=path;
    if(now.margin<stroke)return output;
    let angle=49.5;
    const line=lineParameters(pitch,yaw-now.rotation);
    const closingHeight=now.height-stroke;
    output.closingHeight=closingHeight;
    for(;angle>=0;angle-=.5){
      // With the model's lower circle touched by the pad, cylinder height
      // remains fixed during closure. Only commanded inward jaw motion is tested.
      if(jawDistance(angle,pose,line,offset,closingHeight,radius-.02)<radius-.02)break;
    }
    output.angle=Math.max(0,angle+.5);
    output.status=angle>=0?'jaw':now.margin-stroke<.35?'edge':'closed';
    if(angle<0){
      output.radialClearance=jawDistance(0,pose,line,offset,closingHeight,Infinity)-radius;
      if(output.radialClearance<.15)output.status='edge';
    }
    return output;
  };
}
if(typeof module!=='undefined'&&module.exports)module.exports=makeSolver;
