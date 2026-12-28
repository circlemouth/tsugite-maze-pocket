// Use the PIP18 v2 fork, socket and retaining posts without scaling.
use <frame.scad>
$fn=88;
module path_frame(d, ports, inlet) {
  $fn=64;
  module at(t) {
    translate([(t[0]-.5)*d,0,0]) rotate(t[1]) children();
  }
  intersection() {
    union() for(x=d>0 ? [-d/2,d/2] : [0]) spindle(x,0,0);
    difference(){
      union(){
        difference(){
          union(){
            translate([-9-d/2,-6.3,0]) cube([18+d,12.6,23.2]);
            for(t=ports) if(t[1]!=0) at(t)translate([0,-6,0])cube([9,12,23.2]);
          }
          for(t=ports) at(t)clearance_cut();
        }
        for(t=ports) at(t)male();
      }
      if(inlet) translate([-9-d/2,0,0]) receiver();
    }
  }
}

module follower(rock,e,offset,tip,stroke) {
  $fn=112;
  module capsule(h,v,r){
    hull() for(i=[-1,1])translate([i*h,i*v])circle(r=r);
  }
  module guide(y,m){
    // Loft the shoulder only between 0.8 and 2.0. A single convex hull
    // across all three levels would also widen the retaining neck.
    hull()for(i=[-1,1])translate([0,y+i*m,-.1])cylinder(r=3.02,h=.9);
    hull()for(i=[-1,1])translate([0,y+i*m,.8])cylinder(r1=3.02,r2=2.02,h=1.2);
    hull()for(i=[-1,1])translate([0,y+i*m,2])cylinder(r=2.02,h=1.5);
  }
  translate([0,offset,0])difference(){
    linear_extrude(3.2)difference(){
      if(rock)hull(){
        capsule(0,e+.1,8.55);
        translate([0,-14])circle(r=4.35);
        translate([0,tip])circle(r=2.9);
      }
      else union(){
        capsule(e+.1,0,8.62);
        capsule(0,14+stroke+.1,4.35);
      }
      // The cam has constant width 12.8. Leave 0.44 on either side.
      if(rock) capsule(0,e+.16,6.84);
      else capsule(e+.16,0,6.84);
      if(rock)translate([0,tip])circle(r=1.32);
    }
    guide(-14,rock?0:stroke+.1);
    if(!rock)guide(14,stroke+.1);
  }
}
module index_frame(d,slim){
  $fn=64;
  intersection(){
    union(){spindle(-d/2,0,slim?1:0);spindle(d/2,0,2);}
    difference(){
      translate([-9-d/2,-6.3,0])cube([18+d,12.6,23.2]);
      translate([-9-d/2,0,0])receiver();
    }
  }
}
module index_wheel(d,n,pin,r,lock){
  $fn=112;
  difference(){
    linear_extrude(3.4)difference(){
      circle(r=r,$fn=216);
      for(i=[0:n-1])rotate(180+i*360/n){
        translate([d,0])circle(r=lock+.44);
        rotate(180/n)hull()for(x=[d-pin,d+2])translate([x,0])circle(r=1.55);
      }
    }
    rotate_extrude()polygon([[0,-.1],[3,-.1],[3,.8],[2.02,2],[2.02,3.55],[0,3.55]]);
  }
}
module index_driver(p,angles,lock,core,cut,teeth,opening){
  $fn=104;
  difference(){
    union(){
      linear_extrude(3.4)union(){
        circle(r=core,$fn=160);
        difference(){
          circle(r=lock,$fn=192);
          for(a=angles)rotate(a)polygon([[0,0],[15,-15*tan(cut)],[15,15*tan(cut)]]);
        }
      }
      intersection(){
        translate([0,0,3.38])cylinder(r1=core-.06,r2=core-.06+8.62,h=8.62);
        linear_extrude(12)polygon(teeth);
      }
      for(a=angles)rotate(a){
        translate([p,0,0])cylinder(r=1.14,h=3.92,$fn=64);
        hull(){
          translate([p,0,3.84])cylinder(r=1.14,h=.08,$fn=64);
          translate([6.02,0,3.84+p-6.02])cylinder(r=1.14,h=.15,$fn=64);
        }
      }
    }
    rotate_extrude()polygon(opening);
  }
}
