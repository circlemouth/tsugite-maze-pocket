use <../pocket.scad>
include <../profile.scad>
include <upper.scad>
$fn=64;
part="split";
fit=0;
module cyl(x,y,z,r,h){translate([x,y,z])cylinder(r=r,h=h);}
module slot(x,y,w,h,r){
 hull()for(i=[-1,1])translate([x+i*w,y+i*h])circle(r=r);
}
module male(x,y,t){
 translate([x,y])rotate(t)for(j=[-7,7])translate([0,j])tab();
}
module female(x){
 translate([x,0]){
  for(j=[-7,7])translate([0,j])offset(delta=.13)tab();
  translate([-a/2,0])circle(r=11.05);
 }
}
module stud(x,y,z,r=3){
 cyl(x,y,0,r,z);
 cyl(x,y,z,r-.85,2.9);
 translate([x,y,z+2.9])cylinder(r1=r-.85,r2=r-1.35,h=.5);
}
module platform(mode){
 span=(mode=="tall"||mode=="index")?d:mode=="split"?a:0;
 half=(span+a)/2;
 linear_extrude(3.2)difference(){
  union(){
   translate([-half,-a/2])square([2*half,a]);
   if(mode=="split")for(i=[-1,1])male(a/2,i*a/2,i*90);
   else if(mode!="end")male(half,0,0);
   if(mode=="end")hull()for(i=[-1,1])translate([0,i*14])circle(3.6);
  }
  if(mode!="start")female(-half);
 }
 for(x=span==0?[0]:[-span/2,span/2]){
  cyl(x,0,0,4.15,3.6);
  if(mode=="end")cyl(x,0,0,3,5.8);
  else if(mode=="split"){
   cyl(x,0,0,3,7.4);
   cyl(x,0,7.4,2.1,2.9);
   translate([x,0,10.3])cylinder(r1=2.1,r2=1.6,h=.5);
  }else stud(x,0,mode=="index"?(x>0?18.6:15):mode=="tall"?15:7.4);
 }
 if(mode=="end")for(i=[-1,1]){
  cyl(0,i*14,0,2.55,7.4);
  stud(0,i*14,11,1.95);
 }
}
module cap(small=false,large=false){
 linear_extrude(3.4)difference(){circle(small?3.15:large?5.35:4);circle((small?1.10:2.15)+fit/2);}
}
module key(g=0){
 intersection(){circle(4.38+g);square([7.65+2*g,10],center=true);}
}
module rotor(mode){
 difference(){
  union(){
   linear_extrude(3.4)polygon(profile);
   if(mode=="high"){
    cyl(0,0,3.4,5,4.4);
    translate([0,0,7.8])linear_extrude(3.2)key();
   }
   if(mode=="pin")cyl(0,3.55,3.4,1.5,3.5);
   if(mode=="handle")cyl(6.4,0,3.4,2,7);
  }
  if(mode!="pin")cyl(0,0,-.1,3.15,12);
  else cyl(0,0,-.1,3.15,2.6);
 }
}
module top(p){
 linear_extrude(3.2)difference(){polygon(p);key(.16);}
}
module follow(rock){
 linear_extrude(3.2)difference(){
  union(){
   hull()for(j=[-1,1])translate([0,17.55*j])circle(3.55);
   slot(0,0,rock?0:3.55,rock?3.55:0,3.25);
   if(rock)hull()for(t=[-17:17])translate([0,-14])rotate(t)translate([0,28])circle(3.7);
  }
  if(rock){
   translate([0,-14])circle(2.16);
   slot(0,0,0,3.7,1.72);
   for(t=[-17:16])hull()for(u=[t,t+1])translate([0,-14])rotate(u)translate([0,28])circle(2.22);
  }else{
   slot(0,0,3.7,0,1.72);
   for(i=[-1,1])slot(0,i*14,0,3.7,2.15);
  }
 }
}
if(part=="index"||part=="split"||part=="tall"||part=="end"||part=="start"||part=="relay")platform(part);
if(part=="cap"||part=="button"||part=="lid")cap(part=="button",part=="lid");
if(part=="high"||part=="pin"||part=="handle")rotor(part);
if(part=="slide"||part=="rock")follow(part=="rock");
if(part=="p12")top(g12_24);
if(part=="p24")top(g24_12);
if(part=="p12b")top(g12_30);
if(part=="p30b")top(g30_12);
if(part=="p17")top(g17_30);
if(part=="p30")top(g30_17);
if(part=="full")top(g20_20);
if(part=="once")top(s1);
if(part=="twice")top(s2);
// Planetary display: carrier printed upside down.
if(part=="right")mirror([0,1,0])base(true);
if(part=="orbitbase"){
 linear_extrude(3.2)difference(){
  union(){
   square([a,a],center=true);
   hull()for(i=[-1,1])translate([3,i*16])circle(4);
  }
  female(-a/2);
 }
 cyl(0,0,0,4.15,3.6);
 stud(0,0,21.2);
 for(i=[-1,1]){
  cyl(3,i*16,0,3.85,11.4);
  cyl(3,i*16,11.4,2,1.8);
 }
}
if(part=="axis"){
 difference(){
  union(){
   linear_extrude(3.4)polygon(profile);
   cyl(0,0,3.4,5,6.8);
   translate([0,0,10.2])linear_extrude(3.2)orbitkey();
  }
  cyl(0,0,-.1,3.15,15);
 }
}
if(part=="ring"){
 linear_extrude(2)difference(){
  circle(23.5,$fn=160);
  circle(6.25);
  for(i=[-1,1])translate([3,i*16])circle(2.12);
 }
 translate([0,0,2])linear_extrude(4)difference(){circle(23.5,$fn=160);polygon(o40);}
}
module orbitkey(g=0){intersection(){circle(4+g);square([7.35+2*g,10],center=true);}}
if(part=="core")linear_extrude(3.2)difference(){polygon(o12);orbitkey(.12);}
if(part=="planet")linear_extrude(3.2)difference(){polygon(o14);circle(2.17);}
if(part=="carrier"){
 linear_extrude(3.4)difference(){
  slot(0,0,13.1,0,4.25);
  circle(3.15);
  for(i=[-1,1])translate([i*7,0])circle(1.7);
 }
 for(i=[-1,1])cyl(i*13.1,0,3.4,2,3.9);
}
// Four station external Geneva. The left wheel passes underneath the cross.
if(part=="driver"){
 linear_extrude(3.2)difference(){
  circle(18.68,$fn=144);
  key(.16);
 }
 cyl(d/sqrt(2),0,3.2,1.45,3.4);
 translate([0,0,3.2])linear_extrude(3.4)difference(){
  circle(10.6,$fn=128);
  circle(5.85);
  polygon([[0,0],[5,-20],[5,20]]);
 }
}
if(part=="cross"){
 linear_extrude(3.2)difference(){
  circle(17.95,$fn=160);
  key(.16);
  for(i=[0:90:270]){
   rotate(i)slot(13.8,0,7,0,1.68);
   rotate(i+45)translate([d,0])circle(11.02,$fn=128);
  }
 }
}
if(part=="higher"){
 difference(){
  union(){
   linear_extrude(3.4)polygon(profile);
   cyl(0,0,3.4,4.75,8);
   translate([0,0,11.4])linear_extrude(3.2)key();
  }
  cyl(0,0,-.1,3.15,16);
 }
}
