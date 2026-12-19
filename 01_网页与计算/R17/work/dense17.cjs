const fs=require('node:fs');
const model=require('./capture-space.js');
function bin(n){const b=fs.readFileSync('work/'+n+'R14space.bin');return new Float32Array(b.buffer,b.byteOffset,b.length/4);}
const solve=model({upper:new Float32Array(fs.readFileSync('work/upperR17space.bin').buffer),trigger:bin('trigger'),fixed:bin('fixed'),jaws:bin('jaw')});
function small(r){return [r.offset,r.pitch,r.yaw,r.status,r.angle,r.initial.height,r.final.height,r.final.rotation,r.final.tilt,r.final.margin,r.radialClearance??null];}

const rows=[];
const part=Number(process.argv[2]),jobs=Number(process.argv[3]);
const offsets=Array.from({length:13},(_,i)=>2*i-12);
const pitches=Array.from({length:25},(_,i)=>2*i-24);
const yaws=Array.from({length:37},(_,i)=>2.5*i-45);
const started=Date.now();
for(let i=0;i<offsets.length;i++){
 if(i%jobs!==part)continue;
 for(const pitch of pitches){
  for(const yaw of yaws){
   const args=[50,offsets[i],pitch,yaw];
   const first=small(solve(...args,{precision:1}));
   const second=small(solve(...args,{precision:.5}));
   first.push(...second.slice(3));
   rows.push(first);
  }
  fs.writeFileSync('work/r17Part'+part+'.json',JSON.stringify(rows));
 }
 console.log(offsets[i],rows.length,(Date.now()-started)/1000);
}
