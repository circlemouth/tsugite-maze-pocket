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
// Opposing lips trap the tongue vertically; shallow slide fit in X.
module key(clear=0){
 rotate([90,0,90])linear_extrude(2.75+clear)
 offset(delta=clear)polygon([[-2.65,18.5],[2.65,18.5],[2.65,20.6],[3.85,21.9],[2.65,23.2],[2.65,25],[-2.65,25],[-2.65,23.2],[-3.85,21.9],[-2.65,20.6]]);
}
module port(t){
 rotate([0,0,t])translate([8.75,0,0])key();
}
module outline(){
 w=9+span/2;
 difference(){
  union(){
   translate([-w,-6.3,0])cube([w*2,12.6,23.2]);
   translate([span/2,0,0]){
    if(kind=="Left"||kind=="Split"){translate([-6,0,0])cube([12,9,23.2]);port(90);}
    if(kind=="Right"||kind=="Split"){translate([-6,-9,0])cube([12,9,23.2]);port(-90);}
    if(kind!="Geneva"&&kind!="Orbit"&&kind!="Left"&&kind!="Right"&&kind!="Split"&&!follower())port(0);
   }
   if(kind=="Orbit")translate([0,-4,0])cube([19,8,23.2]);
   if(follower())translate([-3.5,-17,0])cube([7,kind=="Rock"?18:34,23.2]);
  }
  if(kind!="Start")translate([-w-.12,0,0])key(.18);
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
