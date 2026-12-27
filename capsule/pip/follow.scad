$fn=88;
rock=false;
module slot(h,v,r){
 hull()for(i=[-1,1])translate([i*h,i*v,0])circle(r=r);
}
module guide(x,y,mov){
 translate([x,y,0])hull()for(i=[-1,1])translate([0,i*mov,0])rotate_extrude()polygon([[0,-.2],[3,-.2],[3,1],[2,2.2],[2,3.6],[0,3.6]]);
}
difference(){
 linear_extrude(3.2)difference(){
  if(rock)hull(){
   slot(0,2.1,8.65);
   translate([0,-14])circle(r=4.3);
   translate([0,14])circle(r=3.1);
  }
  else translate([0,2])union(){
   slot(2,0,8.9);
   slot(0,16.1,4.4);
  }
  if(rock)slot(0,2.2,6.96);
  else translate([0,2])slot(2.2,0,6.96);
 }
 if(rock)guide(0,-14,0);
 else for(y=[-14,14])guide(0,y+2,2.15);
}
