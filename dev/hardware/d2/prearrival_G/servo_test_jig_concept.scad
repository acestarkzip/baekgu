// BAEKGU STS3215-C018 single-servo bench fixture — PRELIMINARY CONCEPT ONLY
// No print-ready horn interface: spline/pilot/bolt data are intentionally unset.
// Render PART="cradle" or PART="arm_blank" separately. Do not use as a rated test fixture.
PART = "cradle"; // "cradle" | "arm_blank"
$fn=64;
body_x=45.2; body_y=24.7; body_z=35.0; // nominal envelope from vendor info, verify actual unit
clearance=0.8; base_x=82; base_y=66; base_t=8; wall_t=4; wall_h=12;
strap_slot_w=4.5; strap_slot_l=14; bolt_d=3.4;
arm_len=112; arm_w=20; arm_t=6; load_hole_d=5.2; hub_blank_d=28;
module cradle(){
  difference(){
    union(){
      cube([base_x,base_y,base_t],center=true);
      // shallow side rails keep the body from sliding; retain open access for straps
      for(y=[-1,1]) translate([0,y*(body_y/2+clearance+wall_t/2),base_t/2+wall_h/2]) cube([body_x+2*clearance,wall_t,wall_h],center=true);
      for(x=[-1,1]) translate([x*(body_x/2+clearance+wall_t/2),0,base_t/2+wall_h/2]) cube([wall_t,body_y+2*clearance,wall_h],center=true);
    }
    // strap slots in the base: tie-down position is adjustable after cable clearance check
    for(x=[-27,27], y=[-22,22]) translate([x,y,0]) cube([strap_slot_l,strap_slot_w,base_t+1],center=true);
    // bench mounting holes; diameter is a provisional clearance for M3 fasteners
    for(x=[-34,34],y=[-25,25]) translate([x,y,0]) cylinder(d=bolt_d,h=base_t+1,center=true);
  }
}
module arm_blank(){
  difference(){
    union(){
      cylinder(d=hub_blank_d,h=arm_t);
      translate([hub_blank_d/2,0,arm_t/2]) cube([arm_len-hub_blank_d/2,arm_w,arm_t],center=false);
    }
    // Load positions measured from nominal rotation axis center: 50/75/100 mm
    for(r=[50,75,100]) translate([r,0,arm_t/2]) cylinder(d=load_hole_d,h=arm_t+1,center=true);
    // No spline/bolt hole here by design; make an adapter only after measuring supplied horn.
  }
}
if(PART=="cradle") cradle();
else if(PART=="arm_blank") arm_blank();
else echo("Unknown PART");
