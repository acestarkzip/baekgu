// BAEKGU D2 single-leg parametric starter — PRELIMINARY, mm
// Owner-locked D2 layout: thigh and knee servo housings are both fixed to shoulder-side carrier.
// Thigh servo axis T; knee servo axis S drives the D2 S-C, B-C, A-P, K-P linkage.
// Datum/fit starter only; load-bearing carrier and transverse stack-up need measurement.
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
// C018 baseline and the only two post-coupon fit values to tune.
// FIT_CLEARANCE_MM is per-side radial clearance; 0.20 matches coupon C020.
FIT_CLEARANCE_MM=0.20;
// From the near short case end face to output-axis center. STEP baseline; confirm by side photo.
SERVO_AXIS_FROM_CASE_END_MM=10.2;
// Fixed FEETECH C018 nominal case envelope; reference values, not tuning controls.
servo_w=24.7; servo_h=35; servo_l=45.2;
// C018 output shaft and v0.3 accepted SO-ARM100 horn reference geometry.
shaft_pilot_d=5.9; horn_pcd=14; horn_bolt_count=4; horn_bolt_d=3;
pocket_clearance=FIT_CLEARANCE_MM;
servo_axis_from_case_center_mm=servo_l/2-SERVO_AXIS_FROM_CASE_END_MM;
axis_pin_d=0; mount_bolt_d=0; cable_exit_w=0; cable_exit_h=0; // structural/layout gates remain unset
axis_gauge_boss_d=20; axis_gauge_web_w=12; shaft_pilot_clearance=FIT_CLEARANCE_MM;
show_servo_case_envelopes=false; // preview only; case orientation still needs the full 3D layout
PART="preview"; // preview, shoulder_axis_gauge, thigh, shin, knee_crank, long_link, short_link, foot
if(PART!="preview") {
 assert(FIT_CLEARANCE_MM>=0 && FIT_CLEARANCE_MM<=0.5,"Use a fit value represented by the printed coupon");
 assert(SERVO_AXIS_FROM_CASE_END_MM>0 && SERVO_AXIS_FROM_CASE_END_MM<servo_l,"Check the C018 case-end datum");
 assert(servo_w>0 && servo_h>0 && servo_l>0 && pocket_clearance>0,"C018 body envelope and fit clearance");
 assert(shaft_pilot_d>0 && horn_pcd>0 && horn_bolt_count>=1 && horn_bolt_d>0,"Check C018 output/horn reference interface");
 assert(axis_pin_d>0 && mount_bolt_d>0,"Set structural joint pin and fastener design");
 assert(cable_exit_w>0 && cable_exit_h>0,"Measure cable and connector envelope");
 assert(pad_t>0 && pad_t<shin_to_contact_mm,"Set actual pad thickness");
 assert(shaft_pilot_clearance>0,"Set measured shaft fit clearance for gauge");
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
// Preview keep-out: axis point is located SERVO_AXIS_FROM_CASE_END_MM from the near end.
module servo_case_proxy(p,case_angle=0) {
 translate([p[0],p[1],0]) rotate([0,0,case_angle])
   translate([servo_axis_from_case_center_mm,0,0])
     cube([servo_l+2*FIT_CLEARANCE_MM,servo_h+2*FIT_CLEARANCE_MM,servo_w+2*FIT_CLEARANCE_MM],center=true);
}
module thigh() linkpart(T,K,plate_w);
module shin() {
 q=[K[0]+(FOOT[0]-K[0])*shin_axis_to_pad_back/shin_to_contact_mm,
    K[1]+(FOOT[1]-K[1])*shin_axis_to_pad_back/shin_to_contact_mm];
 linkpart(K,q,plate_w);
}
module shoulder_axis_gauge() difference() {
 // Non-load-bearing datum gauge for the two owner-locked shoulder-side axes T and S.
 hull() {
   translate([T[0],T[1],0]) cylinder(d=axis_gauge_boss_d,h=plate_t,center=true);
   translate([S[0],S[1],0]) cylinder(d=axis_gauge_boss_d,h=plate_t,center=true);
 }
 for(p=[T,S]) translate([p[0],p[1],0])
   cylinder(d=shaft_pilot_d+2*shaft_pilot_clearance,h=plate_t+2,center=true);
}
module knee_crank() linkpart(K,P);
module long_link() linkpart(A,P);
module short_link() linkpart(B,C);
module foot() cube([24,18,plate_t],center=true);
if(PART=="preview") {
 if(show_servo_case_envelopes) {
   color([0.25,0.45,1.0,0.35]) { servo_case_proxy(T,0); servo_case_proxy(S,0); }
 }
 color("silver") { bar(T,K,plate_w); bar(K,FOOT,plate_w); }
 color("limegreen") for(p=[T,S,K,P,A,B,C]) translate([p[0],p[1],0]) cylinder(d=5,h=plate_t+1,center=true);
 // Both actuator axes are shoulder-fixed: T drives thigh, S drives the D2 knee linkage.
 color("blue") for(p=[T,S]) translate([p[0],p[1],0]) cylinder(d=10,h=plate_t+2,center=true);
 // orange rings are range markers, not validated load-bearing stop faces
 color("orange") for(p=[T,K]) translate([p[0],p[1],0]) difference() {
  cylinder(d=30,h=plate_t,center=true); cylinder(d=18,h=plate_t+2,center=true);
 }
 color("red") translate([FOOT[0],FOOT[1],0]) cylinder(d=12,h=plate_t+1,center=true);
} else if(PART=="shoulder_axis_gauge") shoulder_axis_gauge();
else if(PART=="thigh") thigh();
else if(PART=="shin") shin();
else if(PART=="knee_crank") knee_crank();
else if(PART=="long_link") long_link();
else if(PART=="short_link") short_link();
else if(PART=="foot") foot();
