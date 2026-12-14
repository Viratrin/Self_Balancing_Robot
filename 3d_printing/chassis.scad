// Millimetres. Assembly shows the electronics on the factory holder.
// Select compact for the loose breadboard or frame for printed core only.
part = "assembly";
module cheek() { linear_extrude(4) difference() { union() {
translate([-41,-7]) square([82,11.4]);
translate([-41,-2]) square([22,102]);
translate([19,-2]) square([22,102]);
translate([-41,34]) square([82,16]);
translate([-41,88]) square([82,16]);
} union() {
translate([-10.45,-1.7]) square([3.3999999999999995,3.4]);
translate([7.05,-1.7]) square([3.3999999999999995,3.4]);
translate([-38.2,39.8]) square([16.400000000000002,4.400000000000006]);
translate([21.8,39.8]) square([16.400000000000002,4.400000000000006]);
translate([-38.2,93.8]) square([16.400000000000002,4.400000000000006]);
translate([21.8,93.8]) square([16.400000000000002,4.400000000000006]);
} } }
module battery() { linear_extrude(4) difference() { union() {
translate([-64,-52]) square([128,104]);
translate([-38,-64]) square([16,12]);
translate([-38,52]) square([16,12]);
translate([22,-64]) square([16,12]);
translate([22,52]) square([16,12]);
} union() {
translate([40.3,-11.51]) square([2.700000000000003,2.6999999999999993]);
translate([40.3,8.81]) square([2.700000000000003,2.6999999999999993]);
translate([53,-11.51]) square([2.700000000000003,2.6999999999999993]);
translate([53,8.81]) square([2.700000000000003,2.6999999999999993]);
translate([36.49,-7.699999999999999]) square([2.700000000000003,2.6999999999999993]);
translate([36.49,5]) square([2.700000000000003,2.6999999999999993]);
translate([56.809999999999995,-7.699999999999999]) square([2.700000000000003,2.6999999999999993]);
translate([56.809999999999995,5]) square([2.700000000000003,2.6999999999999993]);
translate([-30,-43.75]) square([8,3.5]);
translate([-30,40.25]) square([8,3.5]);
translate([6,-43.75]) square([8,3.5]);
translate([6,40.25]) square([8,3.5]);
translate([-52.75,-22]) square([3.5,8]);
translate([-52.75,14]) square([3.5,8]);
translate([30.25,-22]) square([3.5,8]);
translate([30.25,14]) square([3.5,8]);
translate([44,-38]) square([10,12]);
translate([44,26]) square([10,12]);
translate([-34.25,-59.7]) square([8.5,3.4000000000000057]);
translate([-34.25,56.3]) square([8.5,3.4000000000000057]);
translate([25.75,-59.7]) square([8.5,3.4000000000000057]);
translate([25.75,56.3]) square([8.5,3.4000000000000057]);
} } }
module electronics() { linear_extrude(4) difference() { union() {
translate([-57,-52]) square([114,104]);
translate([-38,-64]) square([16,12]);
translate([-38,52]) square([16,12]);
translate([22,-64]) square([16,12]);
translate([22,52]) square([16,12]);
} union() {
translate([-22,-47.75]) square([6,3.5]);
translate([-22,44.25]) square([6,3.5]);
translate([16,-47.75]) square([6,3.5]);
translate([16,44.25]) square([6,3.5]);
translate([-32.75,-25]) square([3.5,6]);
translate([-32.75,19]) square([3.5,6]);
translate([29.25,-25]) square([3.5,6]);
translate([29.25,19]) square([3.5,6]);
translate([-6,-50.5]) square([12,8]);
translate([-6,42.5]) square([12,8]);
translate([-50.2,-39.2]) square([8.400000000000006,10.400000000000002]);
translate([-54.199999999999996,-36.5]) square([2.799999999999997,5]);
translate([-40.6,-36.5]) square([2.799999999999997,5]);
translate([-50.2,28.8]) square([8.400000000000006,10.400000000000002]);
translate([-54.199999999999996,31.5]) square([2.799999999999997,5]);
translate([-40.6,31.5]) square([2.799999999999997,5]);
translate([41.8,-39.2]) square([8.400000000000006,10.400000000000002]);
translate([37.800000000000004,-36.5]) square([2.799999999999997,5]);
translate([51.4,-36.5]) square([2.799999999999997,5]);
translate([41.8,28.8]) square([8.400000000000006,10.400000000000002]);
translate([37.800000000000004,31.5]) square([2.799999999999997,5]);
translate([51.4,31.5]) square([2.799999999999997,5]);
translate([-34.25,-59.7]) square([8.5,3.4000000000000057]);
translate([-34.25,56.3]) square([8.5,3.4000000000000057]);
translate([25.75,-59.7]) square([8.5,3.4000000000000057]);
translate([25.75,56.3]) square([8.5,3.4000000000000057]);
} } }
module holderRail() { linear_extrude(8) difference() { union() {
translate([-82,0]) square([164,14]);
translate([-82,14]) square([4,5]);
translate([78,14]) square([4,5]);
translate([-39,-6]) square([10,6]);
translate([29,-6]) square([10,6]);
} union() {
translate([-72,4]) square([6,4]);
translate([-37,4]) square([6,4]);
translate([31,4]) square([6,4]);
translate([66,4]) square([6,4]);
} } }
module key() { linear_extrude(3) difference() { union() {
translate([-4,0]) square([8,12]);
translate([-7,12]) square([14,4]);
} union() {

} } }
module gauge() { linear_extrude(4) difference() { union() {
translate([-15,-7]) square([30,11.4]);
} union() {
translate([-10.45,-1.7]) square([3.3999999999999995,3.4]);
translate([7.05,-1.7]) square([3.3999999999999995,3.4]);
} } }
module spacer() { linear_extrude(3) difference() { union() {
translate([-2.5,-2.5]) square([5,5]);
} union() {
translate([-1.35,-1.35]) square([2.7,2.7]);
} } }
module assembly() {
color("SlateGray") translate([0,-52,0]) rotate([90,0,0]) cheek();
color("SlateGray") translate([0,56,0]) rotate([90,0,0]) cheek();
color("LightSteelBlue") translate([0,0,40]) battery();
color("DarkOrange") translate([-30,-56.5,32]) rotate([90,0,0]) key();
color("DarkOrange") translate([-30,59.5,32]) rotate([90,0,0]) key();
color("DarkOrange") translate([30,-56.5,32]) rotate([90,0,0]) key();
color("DarkOrange") translate([30,59.5,32]) rotate([90,0,0]) key();
color("LightSteelBlue") translate([0,0,94]) electronics();
color("DarkOrange") translate([-30,-56.5,86]) rotate([90,0,0]) key();
color("DarkOrange") translate([-30,59.5,86]) rotate([90,0,0]) key();
color("DarkOrange") translate([30,-56.5,86]) rotate([90,0,0]) key();
color("DarkOrange") translate([30,59.5,86]) rotate([90,0,0]) key();
}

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
if (part == "cheek") cheek();
if (part == "battery") battery();
if (part == "electronics") electronics();
if (part == "holderRail") holderRail();
if (part == "key") key();
if (part == "gauge") gauge();
if (part == "spacer") spacer();
