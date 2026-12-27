$fn=80;
part="arm";
if(part=="arm"){
 include <work/drive.scad>
 difference(){
  union(){
   linear_extrude(3.4)polygon(arc);
   intersection(){translate([0,0,3.39])cylinder(r1=3.94,r2=12.55,h=8.61);linear_extrude(12)polygon(teeth);}
  }
  rotate_extrude()polygon([[0,-.1],[3.42,-.1],[3.46,.8],[2.41,2],[2.41,4],[2.88,4.6],[2.76,12.1],[0,12.1]]);
 }
 translate([-18/sqrt(2),0,0])cylinder(r=1.22,h=4.05);
 hull(){
  translate([-18/sqrt(2),0,3.94])cylinder(r=1.22,h=.06);
  translate([-7.15,0,9.5])cylinder(r=1.23,h=.25);
 }
}
if(part=="wheel")difference(){ linear_extrude(3.4)
 rotate(45)difference(){
  circle(r=13.61,$fn=144);
  for(t=[0:90:270]){
   rotate(t)hull()for(x=[5.16,15])translate([x,0])circle(1.62);
   rotate(t+45)translate([18,0])circle(8.4,$fn=96);
  }
 }
 rotate_extrude() polygon([[0,-.1],[2.98,-.1],[2.98,.8],[1.99,2],[1.99,3.6],[0,3.6]]);
}
if(part=="rim"){
 import("work/ring.stl",convexity=10);
 import("work/FOrbit.stl",convexity=6);
}
