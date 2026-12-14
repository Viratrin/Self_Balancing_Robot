// Run with Node.js. All dimensions are millimetres. No external packages.
const fs = require('node:fs');
const path = require('node:path');
const out = __dirname;
const span = 104;           // clear distance between the cheeks
const cheekT = 4;
const deckT = 4;
const tabX = 30;            // distance forward/aft from motor centre
const tabW = 16;
const deckLevels = [40, 94]; // deck undersides above the gearbox screw row
const clearance = 0.40;     // total clearance in each tab dimension
const motorPitch = 17.5;
const motorBore = 3.4;
const bridgeLow = -7;
const bridgeHigh = 4.4;     // gearbox face ends 6.4 mm above the screw row
const edge = span / 2;
const tabEnd = edge + cheekT + 8;
const keyY = edge + cheekT + 2.0;

// A profile is the union of solid rectangles minus its through-cuts.
const rect = (x,y,w,h) => [x-w/2,y-h/2,x+w/2,y+h/2];
const profile = (t, solids, cuts=[]) => ({t, solids, cuts});
const signs = [-1,1];
const screwPair = signs.map(s => rect(s*motorPitch/2,0,motorBore,motorBore));
const cheek = profile(cheekT, [
  rect(0,(bridgeLow+bridgeHigh)/2,82,bridgeHigh-bridgeLow), rect(-30,49,22,102), rect(30,49,22,102),
  ...deckLevels.map(z => rect(0,z+2,82,16))
], [...screwPair, ...deckLevels.flatMap(z => signs.map(s =>
  rect(s*tabX,z+deckT/2,tabW+clearance,deckT+clearance)))]);
function deck(halfDepth, extra) {
  const solids = [rect(0,0,2*halfDepth,span)];
  const cuts = [...extra];
  for (const sx of signs) for (const sy of signs) {
    solids.push(rect(sx*tabX,sy*(edge+(tabEnd-edge)/2),tabW,tabEnd-edge));
    cuts.push(rect(sx*tabX,sy*keyY,8.5,3.4));
  }
  return profile(deckT,solids,cuts);
}
const sensorHoles = [];
// Both board orientations are available; use one four-hole pattern.
for (const [dx,dy] of [[6.35,10.16],[10.16,6.35]]) {
  for (const sx of signs) for (const sy of signs)
    sensorHoles.push(rect(48+sx*dx,sy*dy,2.7,2.7));
}
const battery = deck(64, [
  ...sensorHoles,
  ...[-26,10].flatMap(x => [-42,42].map(y => rect(x,y,8,3.5))),
  ...[-51,32].flatMap(x => [-18,18].map(y => rect(x,y,3.5,8))),
  ...[-32,32].map(y=>rect(49,y,10,12))
]);
const electronics = deck(57, [
  ...[-19,19].flatMap(x => [-46,46].map(y => rect(x,y,6,3.5))),
  ...[-31,31].flatMap(x => [-22,22].map(y => rect(x,y,3.5,6))),
  ...[-46.5,46.5].map(y=>rect(0,y,12,8)),
  ...[-46,46].flatMap(x=>[-34,34].flatMap(y=>[
    rect(x,y,8.4,10.4), rect(x-6.8,y,2.8,5), rect(x+6.8,y,2.8,5)
  ]))
]);
// Upright crossrails support the complete factory holder above the deck keys.
// Local coordinates are lateral distance and height above the electronics deck.
const holderRail = profile(8,[
  rect(0,7,164,14), ...signs.map(s=>rect(s*80,16.5,4,5)),
  ...signs.map(s=>rect(s*34,-3,10,6))
],[-69,-34,34,69].map(y=>rect(y,6,6,4)));
const key = profile(3, [rect(0,6,8,12),rect(0,14,14,4)]);
const gauge = profile(cheekT,[rect(0,(bridgeLow+bridgeHigh)/2,30,bridgeHigh-bridgeLow)],screwPair);
const spacer = profile(3,[rect(0,0,5,5)],[rect(0,0,2.7,2.7)]);
const parts = {cheek,battery,electronics,holderRail,key,gauge,spacer};

function mesh(p) {
  const all = [...p.solids,...p.cuts];
  const coords = (axis) => [...new Set(all.flatMap(r =>
    [r[axis],r[axis+2]].map(v=>Number(v.toFixed(5)))))].sort((a,b)=>a-b);
  const xs=coords(0), ys=coords(1);
  const inside = (x,y,rs) => rs.some(r=>x>r[0] && x<r[2] && y>r[1] && y<r[3]);
  const occupied = xs.slice(1).map((v,i)=>ys.slice(1).map((w,j)=>{
    const x=(v+xs[i])/2,y=(w+ys[j])/2;
    return inside(x,y,p.solids) && !inside(x,y,p.cuts);
  }));
  const faces=[];
  const quad=(a,b,c,d)=>faces.push([a,b,c],[a,c,d]);
  for(let i=0;i<xs.length-1;i++) for(let j=0;j<ys.length-1;j++){
    if(!occupied[i][j]) continue;
    const a=[xs[i],ys[j],0], b=[xs[i+1],ys[j],0];
    const c=[xs[i+1],ys[j+1],0], d=[xs[i],ys[j+1],0];
    const [A,B,C,D]=[a,b,c,d].map(([x,y])=>[x,y,p.t]);
    quad(d,c,b,a); quad(A,B,C,D);
    if(!occupied[i]?.[j-1]) quad(a,b,B,A);
    if(!occupied[i+1]?.[j]) quad(b,c,C,B);
    if(!occupied[i]?.[j+1]) quad(c,d,D,C);
    if(!occupied[i-1]?.[j]) quad(d,a,A,D);
  }
  return faces;
}
function saveSTL(name, faces) {
  const bytes=Buffer.alloc(84+50*faces.length);
  bytes.writeUInt32LE(faces.length,80);
  faces.forEach(([a,b,c],i)=>{
    const u=b.map((v,k)=>v-a[k]),v=c.map((n,k)=>n-a[k]);
    const cross=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]];
    const norm=Math.hypot(...cross);
    if(!norm) throw Error('Degenerate triangle in '+name);
    [...cross.map(n=>n/norm),...a,...b,...c].forEach((n,k)=>bytes.writeFloatLE(n,84+50*i+4*k));
  });
  fs.writeFileSync(path.join(out,name+'.stl'),bytes);
}

// OpenSCAD uses the same profiles as the meshes, including the clearance cuts.
const shape = r => 'translate(['+r[0]+','+r[1]+']) square(['+(r[2]-r[0])+','+(r[3]-r[1])+']);';
let scad='// Millimetres. Assembly shows the electronics on the factory holder.\n// Select compact for the loose breadboard or frame for printed core only.\npart = "assembly";\n';
for(const [name,p] of Object.entries(parts)) {
  saveSTL(name,mesh(p));
  scad+='module '+name+'() { linear_extrude('+p.t+') difference() { union() {\n'+
    p.solids.map(shape).join('\n')+'\n} union() {\n'+p.cuts.map(shape).join('\n')+'\n} } }\n';
}
scad+='module assembly() {\n';
for(const y of [-edge,edge+cheekT])
  scad+='color("SlateGray") translate([0,'+y+',0]) rotate([90,0,0]) cheek();\n';
for(const [i,z] of deckLevels.entries()) {
  scad+='color("LightSteelBlue") translate([0,0,'+z+']) '+(i?'electronics':'battery')+'();\n';
  for(const sx of signs) for(const sy of signs)
    scad+='color("DarkOrange") translate(['+sx*tabX+','+(sy*keyY+1.5)+','+(z+deckT-12)+']) rotate([90,0,0]) key();\n';
}
scad+='}\n';
scad+=`
module centered_box(x,y,z,dx,dy,dz) {
  translate([x-dx/2,y-dy/2,z]) cube([dx,dy,dz]);
}
module electronics_stack() {
  // Row 1 at the negative end of the breadboard's length. Components are envelopes.
  color("Ivory") centered_box(0,0,0,54.5,83.5,8.5);
  color("MidnightBlue") centered_box(0,-13.97,10.5,25.4,48.26,1.6);
  color("Silver") centered_box(0,-36.6,12.1,9,6,3);
  color("FireBrick") centered_box(-1.27,25.4,10.5,20.32,20.32,1.6);
}
module payload(factory) {
  // Filled blocks mark modelled footprints. Component heights and cable paths vary.
  color("Sienna",0.65) centered_box(-9,0,44,76,76,40);
  color("RoyalBlue") centered_box(48,0,47,17.8,26,1.6);
  for(x=[-6.35,6.35],y=[-10.16,10.16])
    translate([48+x,y,44]) spacer();
  for(s=[-1,1]) {
    color("Gold") centered_box(0,s*(56+9.4),-31.8,22.5,18.8,38.2);
    color("Silver") centered_box(0,s*(56+9.4),6.4,22.5,22.5,25.6);
    // Wheel face location and tyre width are visual assumptions.
    color("DimGray") translate([0,s*86,-20.6]) rotate([90,0,0])
      cylinder(d=65,h=20,center=true,$fn=72);
  }
  if(factory) {
    for(x=[-46,46]) color("DarkCyan") translate([x-4,0,98])
      multmatrix([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1]]) holderRail();
    color("LightSlateGray",0.75) centered_box(0,0,112,107.442,152.4,6.35);
    translate([0,-38,118.35]) rotate([0,0,90]) electronics_stack();
  } else translate([0,0,98]) electronics_stack();
}
if (part=="frame" || part=="assembly" || part=="compact") assembly();
if (part=="assembly" || part=="compact") payload(part=="assembly");
`;
for(const k of Object.keys(parts)) scad+='if (part == "'+k+'") '+k+'();\n';
fs.writeFileSync(path.join(out,'chassis.scad'),scad);
