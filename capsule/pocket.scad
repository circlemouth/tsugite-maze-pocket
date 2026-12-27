include <profile.scad>
$fn=80;
part="kit";
fit=0; // bridge socket diameter adjustment, mm
gap=.13; // socket relief on each edge
module tab(){
 polygon([[-.5,-1.45],[.5,-1.45],[1.05,-2.35],[2.35,-2.35],[2.65,-2.05],[2.65,2.05],[2.35,2.35],[1.05,2.35],[.5,1.45],[-.5,1.45]]);
}
module base(bend=false){
 linear_extrude(3.2) difference(){
  union(){
   translate([-a,-11.2]) square([2*a,bend?11.2+a/2:22.4]);
   if(bend)translate([a/2,a/2])rotate(90)for(y=[-7,7])translate([0,y])tab();
   else for(y=[-7,7])translate([a,y])tab();
  }
  for(y=[-7,7])translate([-a,y])offset(delta=gap)tab();
  translate([-1.5*a,0])circle(r=11.05);
 }
 for(x=[-a/2,a/2])translate([x,0,0]){
  cylinder(h=3.6,r=4.25);
  cylinder(h=7.4,r=3);
  cylinder(h=10.3,r=2.1);
  translate([0,0,10.3])cylinder(h=.5,r1=2.1,r2=1.6);
 }
}
module gear(k){
 linear_extrude(3.4)difference(){
  polygon(profile);
  circle(r=3.15);
  if(k==0)for(i=[0:5])rotate(i*60)translate([6.05,0])circle(r=1.48);
  if(k==1)for(i=[0:2])rotate(i*120)hull(){
   translate([5.65,-1.9])circle(r=1.5);
   translate([5.45,2.35])circle(r=1.35);
  }
 }
}
module bridge(){
 difference(){
  hull()for(x=[-a/2,a/2])translate([x,0,0])cylinder(h=3.4,r=3.85);
  for(x=[-a/2,a/2]) translate([x,0,-.1])cylinder(h=4,d=4.2+fit);
  translate([0,0,-.1])linear_extrude(4)hull()for(x=[-3.6,3.6])translate([x,0])circle(r=1.8);
 }
}
module unit(t){
 color("slategray")base();
 for(i=[0,1])translate([(i-.5)*a,0,3.6])rotate([0,0,i==0?t:10-t])color("ivory")gear(i);
 translate([0,0,7.4])color("slategray")bridge();
}
module kit(bend=false){
 base(bend);
 translate([-11.8,25,0])gear(0);
 translate([11.8,25,0])gear(1);
 translate([0,-18,0])bridge();
}
if(part=="corner")base(true);
if(part=="elbow")kit(true);
if(part=="base")base();
if(part=="sun")gear(0);
if(part=="fan")gear(1);
if(part=="bridge")bridge();
if(part=="kit")kit();
