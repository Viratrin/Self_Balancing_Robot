// Independent checks of exported STL geometry. Dimensions are in millimetres.
const fs=require('node:fs'), path=require('node:path'), assert=require('node:assert/strict');
const tol=0.0001;
function readSolid(name) {
  const f=fs.readFileSync(path.join(__dirname,name+'.stl'));
  const n=f.readUInt32LE(80), edges=new Map(), cells=[], neighbours=Array.from({length:n},()=>[]);
  assert.equal(f.length,84+50*n);
  let volume=0;
  for(let i=0;i<n;i++){
    const o=84+50*i;
    const [a,b,c]=[0,1,2].map(j=>[0,1,2].map(k=>f.readFloatLE(o+12+12*j+4*k)));
    for(const [u,v] of [[a,b],[b,c],[c,a]]){
      const from=u.join(','),to=v.join(','),id=[from,to].sort().join('|');
      if(!edges.has(id)) edges.set(id,[]);
      edges.get(id).push([i,from,to]);
    }
    volume+=a.reduce((v,k,j)=>v+k*(b[(j+1)%3]*c[(j+2)%3]-b[(j+2)%3]*c[(j+1)%3])/6,0);
    // Each top rectangle is emitted as two triangles with a common diagonal.
    if(f.readFloatLE(o+8)>0.99 && a[1]===b[1])
      cells.push([a[0],c[0],a[1],c[1],0,a[2]]);
  }
  for(const uses of edges.values()){
    assert.equal(uses.length,2); const [u,v]=uses;
    assert(u[1]===v[2] && u[2]===v[1]);neighbours[u[0]].push(v[0]);neighbours[v[0]].push(u[0]);
  }
  const seen=new Set([0]), queue=[0];
  for(let i=0;i<queue.length;i++) for(const v of neighbours[queue[i]]) if(!seen.has(v)){seen.add(v);queue.push(v);}
  assert(seen.size===n && volume>0 && cells.length>0,name);
  return cells;
}
const types=['cheek','electronics','battery','key','gauge','spacer','holderRail'];
const solid=Object.fromEntries(types.map(k=>[k,readSolid(k)]));
function transform(box,f) {
  const a=f(box[0],box[2],box[4]), b=f(box[1],box[3],box[5]);
  return a.flatMap((v,i)=>[Math.min(v,b[i]), Math.max(v,b[i])]);
}
function overlaps(a,b) {
  return [0,2,4].every(k=>Math.min(a[k+1],b[k+1])-Math.max(a[k],b[k])>tol);
}
const prints=[];
function place(type,f,optional=false){
  prints.push({type,optional,boxes:solid[type].map(b=>transform(b,f))});
}
for(const s of [-1,1]) place('cheek',(x,z,t)=>[x,s*(52+t),z]);
for(const [type,h] of [['battery',40],['electronics',94]]){
  place(type,(x,y,t)=>[x,y,h+t]);
  for(const x of [-30,30]) for(const y of [-58,58]) place('key',(u,v,t)=>[x+u,y+t-1.5,h-8+v]);
}
for(const x of [-46,46]) place('holderRail',(u,v,t)=>[x+t-4,u,98+v],true);
for(const x of [-6.35,6.35]) for(const y of [-10.16,10.16])
  place('spacer',(u,v,t)=>[48+x+u,y+v,44+t]);
for(let i=0;i<prints.length;i++)for(const p of prints.slice(i+1))
  assert(!p.boxes.some(a=>prints[i].boxes.some(b=>overlaps(a,b))),p.type+' interferes with '+prints[i].type);

function clear(name,b,parts=prints){
  for(const p of parts)assert(!p.boxes.some(a=>overlaps(a,b)),name+' interferes with '+p.type);
}
for(const shift of [-1,0,1]) clear('loaded pack',[-47+shift,29+shift,-38,38,44,84]);
clear('IMU PCB, long axis lateral',[39.1,56.9,-13,13,47,48.6]);
clear('IMU PCB, long axis fore/aft',[35,61,-8.9,8.9,47,48.6]);
clear('lateral Qwiic plug service volume',[44,52,13,33,47,55]);
clear('forward Qwiic plug service volume',[61,81,-4,4,47,55]);
clear('factory holder at maximum drawing tolerance',[-53.785,53.785,-76.264,76.264,112,118.48]);
const basic=prints.filter(p=>!p.optional);
clear('loose breadboard',[-27.25,27.25,-41.75,41.75,98,106.5],basic);
clear('compact USB approach',[-7,7,-86,-37,108,119],basic);
clear('factory USB approach',[36,86,-45,-31,128,142]);
for(const s of [-1,1]){
  const mirror=(b)=>transform(b,(x,y,z)=>[x,s*y,z]);
  clear('gearbox',mirror([-11.25,11.25,56,74.8,-31.8,6.4]));
  clear('motor can',mirror([-11.25,11.25,54.15,76.65,6.4,32]));
  clear('inboard shaft keep-out',mirror([-4,4,45.5,56,-24.6,-16.6]));
}
const nearest=(lo,hi,c)=>Math.max(lo-c,c-hi,0);
for(const p of prints)for(const b of p.boxes){
  // Test the full wheel disk against all printed matter extending beyond either gearbox.
  if(b[3]>=74.8 || b[2]<=-74.8)
    assert(Math.hypot(nearest(b[0],b[1],0),nearest(b[4],b[5],-20.6))>32.5);
}
let minGround=Infinity;
for(let deg=-25;deg<=25;deg+=0.25){
  const rad=deg*Math.PI/180;
  for(const p of prints)for(const b of p.boxes)for(const x of [b[0],b[1]])
    minGround=Math.min(minGround,32.5+(b[4]+20.6)*Math.cos(rad)-x*Math.sin(rad));
}
assert(minGround>20);
console.log('PASS: seven connected closed meshes; printed parts and modelled hardware clear.');
console.log('Minimum printed-frame ground clearance through +/-25 degrees:', minGround.toFixed(1),'mm.');
