// Port coordinates in mm. Positive X = insertion. No slicer support.
$fn=64;
kind="Straight";
span=18;
function follower()=kind=="Slide"||kind=="Rock";
module spindle(x,y,mode){
 translate([x,y,0]){
 p=mode==1?[[1.61,0],[1.61,.8],[.96,1.6],[.96,3.8],[2.4,5.4],[2.4,12.6]]:
 mode==2?[[2.55,0],[2.55,.8],[1.55,2],[1.55,3.8],[2.45,4.8],[2.45,12.6]]:
 [[2.98,0],[2.98,.8],[1.93,2],[1.93,4],[2.4,4.6],[2.4,12.6]];
 rotate_extrude()polygon(concat([[0,0]],p,[[13.65,23.6],[0,23.6]]));
 }
}
// Two cantilevers in XY. A cross-section is [x, half-width at neck, half-width at ridge].
// The ridge holds in Z. The two short lobes in XY hold along the insertion axis.
snap=0.42;
clearance=0.13;
root=2.4;
function loop(p)=[
 [p.x,-p.y,10],[p.x,p.y,10],[p.x,p.y,20.6],[p.x,p.z,21.9],
 [p.x,p.y,23.2],[p.x,p.y,25],[p.x,-p.y,25],[p.x,-p.y,23.2],
 [p.x,-p.z,21.9],[p.x,-p.y,20.6]];
function ring(x,b)=[x,2.65+b,3.85+b];
module sweep(sections){
 n=len(sections);
 polyhedron(points=[for(p=sections) each loop(p)],
   faces=concat([[for(j=[0:9])j]],
    [for(i=[0:n-2],j=[0:9])each
     let(k=10*i+j,h=10*i+(j+1)%10)[[k,k+10,h+10],[k,h+10,h]]],
    [[for(j=[9:-1:0])10*(n-1)+j]]),convexity=8);
}
module male(){
 // Root and beam land on the original conical fixed support.
 difference(){
  sweep([[1.95,2.65,2.65],[6.5,2.65,2.65],ring(8.9,0),ring(9.65,0),
         ring(10.25,snap),ring(10.52,snap),ring(11.5,-.16)]);
  // 2.70 mm opening, with a radiused end instead of a sharp notch.
  linear_extrude(26)union(){
    translate([root+1.35,0])circle(1.35);
    translate([root+1.35,-1.35])square([10,2.70]);
  }
 }
}
module clearance_cut(){
 // Keep the front faces as compression stops either side of the fork.
 linear_extrude(26)polygon([[root,-3.52],[7.9,-4.85],[12,-4.85],[12,4.85],[7.9,4.85],[root,3.52]]);
}
module receiver(){
 // Relief begins after the lip; no negative clearance when seated.
 sweep([ring(-.4,.34),ring(0,.27),ring(.28,clearance),ring(.77,clearance),
        ring(1.37,.55),ring(1.77,.55),ring(2.79,.19)]);
}
module fixed(){
 w=9+span/2;
 translate([-w,-6.3,0])cube([w*2,12.6,23.2]);
 translate([span/2,0,0]){
  if(kind=="Left"||kind=="Split")translate([-6,0,0])cube([12,9,23.2]);
  if(kind=="Right"||kind=="Split")translate([-6,-9,0])cube([12,9,23.2]);
 }
 if(kind=="Orbit")translate([0,-4,0])cube([19,8,23.2]);
 if(follower())translate([-3.5,-17,0])cube([7,kind=="Rock"?18:34,23.2]);
}
function outlets()=kind=="Split"?[90,-90]:kind=="Left"?[90]:kind=="Right"?[-90]:
   (kind=="Geneva"||kind=="Orbit"||follower())?[]:[0];
module outline(){
 difference(){
  union(){
   difference(){
    fixed();
    for(t=outlets())translate([span/2,0,0])rotate(t)clearance_cut();
   }
   for(t=outlets())translate([span/2,0,0])rotate(t)male();
  }
  if(kind!="Start")translate([-9-span/2,0,0])receiver();
 }
}
intersection(){
 union(){
  for(x=span==0?[0]:[-span/2,span/2])spindle(x,0,kind=="Relay"?1:(kind=="Orbit"||kind=="Geneva"&&x>0)?2:0);
  if(kind=="Orbit")spindle(16.85,0,2);
  if(follower())for(y=kind=="Slide"?[-14,14]:[-14])spindle(0,y,2);
 }
 outline();
}
