// BAEKGU D2 single-leg parametric starter — PRELIMINARY, mm
// Datum/fit starter only; actual C018 mount and transverse stack-up need measurement.
$fn = 64;
thigh_ctr_mm=130; shin_to_contact_mm=134;
stance_thigh_rad=0.35; stance_knee_rad=-0.52;
thigh_min_rad=-0.35; thigh_max_rad=1.57;
knee_min_rad=-1.57; knee_max_rad=-0.23;
stop_margin_rad=0.02; // preliminary; validate physical clearance
thigh_stop_min_rad=thigh_min_rad-stop_margin_rad;
thigh_stop_max_rad=thigh_max_rad+stop_margin_rad;
knee_stop_min_rad=knee_min_rad-stop_margin_rad;
knee_stop_max_rad=knee_max_rad+stop_margin_rad;
plate_t=5; plate_w=18; link_w=12; edge_margin=5;
cable_d=4; cable_clearance=1.5; pad_t=3;
shin_axis_to_pad_back=shin_to_contact_mm-pad_t;
// Fill all interfaces from caliper measurements; zero is unset and blocks STL export.
servo_w=0; servo_h=0; servo_l=0; pocket_clearance=0;
servo_shaft_x=0; servo_shaft_y=0; // output shaft center from case datum, measured
servo_shaft_offset_measured=false; // set true after entering both offsets, including a measured zero
shaft_pilot_d=0; horn_pcd=0; horn_bolt_count=0; horn_bolt_d=0;
axis_pin_d=0; mount_bolt_d=0; cable_exit_w=0; cable_exit_h=0;
PART="preview"; // preview, shoulder_mount, thigh, shin, knee_crank, long_link, short_link, foot
if(PART!="preview") {
 assert(servo_w>0 && servo_h>0 && servo_l>0 && pocket_clearance>0,"Measure servo body and fit clearance");
 assert(servo_shaft_offset_measured,"Record measured shaft center offset, including a confirmed zero");
 assert(shaft_pilot_d>0 && horn_pcd>0 && horn_bolt_count>=1 && horn_bolt_d>0,"Measure horn/output interface");
 assert(axis_pin_d>0 && mount_bolt_d>0,"Measure joint pin and fastener");
 assert(cable_exit_w>0 && cable_exit_h>0,"Measure cable and connector envelope");
 assert(pad_t>0 && pad_t<shin_to_contact_mm,"Set actual pad thickness");
}
T=[0,0]; S=[-20,-20]; K=[44.5766996676,-122.1184107512];
P=[64.2844829807,-96.0571563967]; A=[14.2621821644,20.4157503530];
B=[-13.5169142197,22.0221564380]; C=[-44.6955836391,3.3497394198];
FOOT=[21.9062648926,-254.1867695171];
module bar(p,q,w=link_w,t=plate_t) { hull() {
 translate([p[0],p[1],0]) cylinder(d=w,h=t,center=true);
 translate([q[0],q[1],0]) cylinder(d=w,h=t,center=true);
}}
module linkpart(p,q,w=link_w) difference() {
 bar(p,q,w);
 for(v=[p,q]) translate([v[0],v[1],0]) cylinder(d=axis_pin_d,h=plate_t+2,center=true);
}
module thigh() linkpart(T,K,plate_w);
module shin() {
 q=[K[0]+(FOOT[0]-K[0])*shin_axis_to_pad_back/shin_to_contact_mm,
    K[1]+(FOOT[1]-K[1])*shin_axis_to_pad_back/shin_to_contact_mm];
 linkpart(K,q,plate_w);
}
module shoulder_mount() difference() {
 translate([S[0],S[1],0]) cube([servo_w+2*pocket_clearance+2*edge_margin,servo_l+2*pocket_clearance+2*edge_margin,plate_t],center=true);
 translate([S[0],S[1],0]) cube([servo_w+2*pocket_clearance,servo_l+2*pocket_clearance,plate_t+2],center=true);
 translate([S[0]+servo_shaft_x,S[1]+servo_shaft_y,0]) cylinder(d=shaft_pilot_d,h=plate_t+2,center=true);
 for(i=[0:horn_bolt_count-1]) translate([S[0]+servo_shaft_x,S[1]+servo_shaft_y,0]) rotate(i*360/horn_bolt_count) translate([horn_pcd/2,0,0])
   cylinder(d=horn_bolt_d,h=plate_t+2,center=true);
 translate([S[0],S[1],0]) cube([cable_exit_w,cable_exit_h,plate_t+2],center=true);
}
module knee_crank() linkpart(K,P);
module long_link() linkpart(A,P);
module short_link() linkpart(B,C);
module foot() cube([24,18,plate_t],center=true);
if(PART=="preview") {
 color("silver") { bar(T,K,plate_w); bar(K,FOOT,plate_w); }
 color("limegreen") for(p=[T,S,K,P,A,B,C]) translate([p[0],p[1],0]) cylinder(d=5,h=plate_t+1,center=true);
 // orange rings are range markers, not validated load-bearing stop faces
 color("orange") for(p=[T,K]) translate([p[0],p[1],0]) difference() {
  cylinder(d=30,h=plate_t,center=true); cylinder(d=18,h=plate_t+2,center=true);
 }
 color("red") translate([FOOT[0],FOOT[1],0]) cylinder(d=12,h=plate_t+1,center=true);
} else if(PART=="shoulder_mount") shoulder_mount();
else if(PART=="thigh") thigh();
else if(PART=="shin") shin();
else if(PART=="knee_crank") knee_crank();
else if(PART=="long_link") long_link();
else if(PART=="short_link") short_link();
else if(PART=="foot") foot();
