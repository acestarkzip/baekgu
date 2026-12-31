// BAEKGU D2 single-leg parametric starter — PRELIMINARY, mm
// Owner-locked D2 layout: thigh and knee servo housings are both fixed to shoulder-side carrier.
// Thigh servo axis T; knee servo axis S drives the D2 S-C, B-C, A-P, K-P linkage.
// Datum/fit starter only; load-bearing carrier and transverse stack-up need measurement.
$fn = 64;
thigh_ctr_mm=130; shin_to_contact_mm=134;
stance_thigh_rad=0.35; stance_knee_rad=-0.52;
// Owner-requested mechanical design working range; controller/register limits
// still need calibration and the coupled D2 inverse mapping.
thigh_min_rad=-0.05; thigh_max_rad=0.70;
knee_min_rad=-1.20; knee_max_rad=-0.30;
// Policy #2 observed 1st–99th percentile range, 64 env and six commands,
// as reported by the user; raw trajectory extrema have not been supplied.
GAIT_THIGH_MIN_RAD=-0.01; GAIT_THIGH_MAX_RAD=0.59; GAIT_THIGH_STEP_RAD=0.05;
GAIT_KNEE_MIN_RAD=-1.16; GAIT_KNEE_MAX_RAD=-0.33; GAIT_KNEE_STEP_RAD=0.05;
// User-requested wider design sweep; it is not a verified clearance.
DESIGN_THIGH_CLEARANCE_MIN_RAD=-0.05; DESIGN_THIGH_CLEARANCE_MAX_RAD=0.70;
DESIGN_KNEE_CLEARANCE_MIN_RAD=-1.20; DESIGN_KNEE_CLEARANCE_MAX_RAD=-0.30;
stop_margin_rad=0.02; // candidate only; stops, tolerances and loads not designed
thigh_stop_min_rad=thigh_min_rad-stop_margin_rad;
thigh_stop_max_rad=thigh_max_rad+stop_margin_rad;
knee_stop_min_rad=knee_min_rad-stop_margin_rad;
knee_stop_max_rad=knee_max_rad+stop_margin_rad;
plate_t=5; plate_w=18; link_w=12; edge_margin=5;
// Preliminary strength revision. Axial stacks, clevises and pivots remain open.
THIGH_PLATE_T_MM=9.0;
SERVO_CRANK_T_MM=15.0;
SHORT_LINK_T_MM=5.0;
KNEE_CRANK_T_MM=5.0;
PAIR_AXIAL_CLEARANCE_MM=2.5; // candidate axial gap; pin stack still unmodelled
cable_d=4; cable_clearance=1.5; pad_t=3;
shin_axis_to_pad_back=shin_to_contact_mm-pad_t;
// Separate fit controls. HORN comes from coupon C010/C020/C030;
// BODY comes from the printed SO-ARM100 Gauge_0 fit. Positive body clearance
// expands each side of the STEP pocket; negative clearance reduces it.
HORN_FIT_CLEARANCE_MM=0.20; // per-side; default matches coupon C020
BODY_POCKET_CLEARANCE_MM=0.00; // per-side signed adjustment; pending Gauge_0 result
BODY_POCKET_CLEARANCE_CONFIRMED=false; // set true only after recording Gauge_0 fit
// Near short case end face to output-axis center; STEP baseline.
SERVO_AXIS_FROM_CASE_END_MM=10.2;
// Fixed motor-seat envelope from SO-ARM100 Motor_holder_SO101_Base/Wrist STEP.
BODY_POCKET_REF_L_MM=45.4; BODY_POCKET_REF_W_MM=24.6; BODY_POCKET_REF_H_MM=35.5;
body_pocket_l_mm=BODY_POCKET_REF_L_MM+2*BODY_POCKET_CLEARANCE_MM;
body_pocket_w_mm=BODY_POCKET_REF_W_MM+2*BODY_POCKET_CLEARANCE_MM;
body_pocket_h_mm=BODY_POCKET_REF_H_MM+2*BODY_POCKET_CLEARANCE_MM;
servo_axis_from_case_center_mm=BODY_POCKET_REF_L_MM/2-SERVO_AXIS_FROM_CASE_END_MM; // 12.5 mm at default
// Fixed C018/output horn reference values; not printer-fit controls.
C018_CASE_L_MM=45.2; C018_CASE_W_MM=24.7; C018_CASE_H_MM=35;
shaft_pilot_d=5.9; horn_pcd=14; horn_bolt_count=4; horn_bolt_d=3;
horn_outer_d=19.95; horn_flange_t=2.5; horn_center_register_d=9.0;
horn_hole_xy=4.9497474683; // PCD14 square rotated 45 degrees, from accepted v0.3 coupon
horn_seat_axial_gap=0.15;
// The validated/default candidate keeps the through register and 1.2 mm
// merge channels. The blind register is an unvalidated coupon variant.
HORN_REGISTER_MODE="through"; // through | blind
HORN_MERGE_CHANNELS=true;
HORN_LAYER_HEIGHT_MM=0.2;
HORN_REGISTER_DEPTH_MM=ceil((horn_flange_t+horn_seat_axial_gap)/HORN_LAYER_HEIGHT_MM)*HORN_LAYER_HEIGHT_MM;
HORN_MIN_LIGAMENT_MM=1.2;
HORN_MERGE_CHANNEL_WIDTH_MM=1.2;
HORN_PREMERGE_WEB_MM=horn_pcd/2-(horn_center_register_d/2+HORN_FIT_CLEARANCE_MM)
  -(horn_bolt_d/2+HORN_FIT_CLEARANCE_MM);
axis_pin_d=0; mount_bolt_d=0; cable_exit_w=0; cable_exit_h=0; // structural/layout gates remain unset
rocker_t_bore_d=8.4; // preliminary clearance for the 8 mm T support shaft; print-fit unverified
axis_gauge_boss_d=20; axis_gauge_web_w=12; shaft_pilot_clearance=HORN_FIT_CLEARANCE_MM;
// Preliminary far-side support bridge. Bearing dimensions are a candidate;
// mounting ears and the servo-to-shaft coupler remain unmeasured.
SUPPORT_SHAFT_D_MM=8.0;
SUPPORT_BEARING_ID_MM=8.0; // SKF W 628/8-2Z candidate
SUPPORT_BEARING_OD_MM=16.0;
SUPPORT_BEARING_W_MM=5.0;
SUPPORT_BEARING_POCKET_CLEARANCE_MM=0.20; // diametral, uncalibrated
SUPPORT_BOSS_WALL_MM=3.3;
SUPPORT_PLATE_T_MM=5.0;
SUPPORT_BEARING_CENTER_Z_MM=37.5;
SUPPORT_BRIDGE_CENTER_Z_MM=SUPPORT_BEARING_CENTER_Z_MM;
show_servo_case_envelopes=false; // preview only; case orientation still needs the full 3D layout
PART="preview"; // preview, shoulder_axis_gauge, shoulder_support_bridge, thigh, servo_crank, shin, knee_crank[_pair], rocker[_pair], long_link[_pair], short_link[_pair], foot
if(PART!="preview" && PART!="shoulder_support_bridge") {
 assert(HORN_FIT_CLEARANCE_MM>=0 && HORN_FIT_CLEARANCE_MM<=0.5,"Use a fit value represented by coupon C010/C020/C030");
 assert(body_pocket_l_mm>0 && body_pocket_w_mm>0 && body_pocket_h_mm>0,"Invalid body pocket clearance adjustment");
 assert(BODY_POCKET_CLEARANCE_CONFIRMED,"Record Gauge_0 fit before exporting a leg component");
 assert(SERVO_AXIS_FROM_CASE_END_MM>0 && SERVO_AXIS_FROM_CASE_END_MM<BODY_POCKET_REF_L_MM,"Check output-axis end datum");
 assert(C018_CASE_L_MM>0 && C018_CASE_W_MM>0 && C018_CASE_H_MM>0,"C018 nominal case reference dimensions");
 assert(shaft_pilot_d>0 && horn_pcd>0 && horn_bolt_count>=1 && horn_bolt_d>0,"Check C018 output/horn reference interface");
 assert(HORN_MERGE_CHANNEL_WIDTH_MM>=HORN_MIN_LIGAMENT_MM,
        "Merged horn-register channels must be at least 1.2 mm wide");
 assert(HORN_REGISTER_MODE=="through" || HORN_REGISTER_MODE=="blind",
        "HORN_REGISTER_MODE must be through or blind");
 assert(HORN_REGISTER_DEPTH_MM>0 && HORN_REGISTER_DEPTH_MM<min(THIGH_PLATE_T_MM,SERVO_CRANK_T_MM),
        "Blind register depth must leave a backing floor");
 assert(axis_pin_d>0 && mount_bolt_d>0,"Set structural joint pin and fastener design");
 assert(cable_exit_w>0 && cable_exit_h>0,"Measure cable and connector envelope");
 assert(pad_t>0 && pad_t<shin_to_contact_mm,"Set actual pad thickness");
 assert(shaft_pilot_clearance>0,"Set horn/output fit clearance");
 if(PART=="rocker") assert(rocker_t_bore_d>0,"Define the independent T-axis rocker bearing/bushing stack");
}
if(PART=="shoulder_support_bridge")
 assert(SUPPORT_BEARING_ID_MM>0 && SUPPORT_BEARING_OD_MM>SUPPORT_BEARING_ID_MM &&
        SUPPORT_BEARING_W_MM>0 && SUPPORT_PLATE_T_MM>0 && SUPPORT_BOSS_WALL_MM>0,
        "Invalid preliminary shaft-bearing support dimensions");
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
// Canonical negative volume for the SO-ARM100 body pocket reference.
// Subtract this from a carrier after its load-bearing outer shape is designed.
module c018_servo_pocket_void() {
 cube([body_pocket_l_mm,body_pocket_h_mm,body_pocket_w_mm],center=true);
}
// Preview of the pocket envelope, centered from the output-axis/end datum.
module servo_case_proxy(p,case_angle=0) {
 translate([p[0],p[1],0]) rotate([0,0,case_angle])
   translate([servo_axis_from_case_center_mm,0,0]) c018_servo_pocket_void();
}
// Link with SO-ARM100 horn seat, center register and four PCD14 M3 pass holes.
// This follows the horn-to-link attachment represented in the SO101 Assembly STEP.
function point_on_segment(p,q,d) = p + (q-p)*(d/norm(q-p));
module tapered_bar(p,q,w0,w1,t) hull() {
 translate([p[0],p[1],0]) cylinder(d=w0,h=t,center=true);
 translate([q[0],q[1],0]) cylinder(d=w1,h=t,center=true);
}
module servo_crank_profile(t) {
 let(p8=point_on_segment(S,C,8.0), p10=point_on_segment(S,C,10.0),
     p11=point_on_segment(S,C,11.0), p14=point_on_segment(S,C,14.0)) {
  bar(S,p8,12.0,t);
  tapered_bar(p8,p10,12.0,16.0,t);
  bar(p10,p11,16.0,t);
  tapered_bar(p11,p14,16.0,12.0,t);
  bar(p14,C,12.0,t);
 }
}
module servo_horn_link(p,q,w=link_w,t=plate_t,crank_profile=false) difference() {
 union() {
   if(crank_profile) servo_crank_profile(t); else bar(p,q,w,t);
   translate([p[0],p[1],0]) cylinder(d=horn_outer_d+2*HORN_FIT_CLEARANCE_MM,h=t,center=true);
 }
 translate([p[0],p[1],t/2-(horn_flange_t+horn_seat_axial_gap)/2])
   cylinder(d=horn_outer_d+2*HORN_FIT_CLEARANCE_MM,h=horn_flange_t+horn_seat_axial_gap+0.02,center=true);
 if(HORN_REGISTER_MODE=="through")
   translate([p[0],p[1],0]) cylinder(d=horn_center_register_d+2*HORN_FIT_CLEARANCE_MM,h=t+2,center=true);
 else
   // Blind register opens from the horn seat face; material remains below it.
   translate([p[0],p[1],t/2-HORN_REGISTER_DEPTH_MM/2])
     cylinder(d=horn_center_register_d+2*HORN_FIT_CLEARANCE_MM,
              h=HORN_REGISTER_DEPTH_MM+0.02,center=true);
 for(sx=[-1,1],sy=[-1,1])
   translate([p[0]+sx*horn_hole_xy,p[1]+sy*horn_hole_xy,0])
     cylinder(d=horn_bolt_d+2*HORN_FIT_CLEARANCE_MM,h=t+2,center=true);
 // C030 printed a 0.4 mm web. If the center-register/M3 ligament is below
 // 1.2 mm, merge each hole pair through a 1.2 mm channel instead of leaving
 // a one-line PLA+ bridge.
 if(HORN_MERGE_CHANNELS && HORN_PREMERGE_WEB_MM<HORN_MIN_LIGAMENT_MM)
  for(sx=[-1,1],sy=[-1,1]) hull() {
   translate([p[0],p[1],0])
     cylinder(d=HORN_MERGE_CHANNEL_WIDTH_MM,h=t+2,center=true);
   translate([p[0]+sx*horn_hole_xy,p[1]+sy*horn_hole_xy,0])
     cylinder(d=HORN_MERGE_CHANNEL_WIDTH_MM,h=t+2,center=true);
  }
 translate([q[0],q[1],0]) cylinder(d=axis_pin_d,h=t+2,center=true);
}
// Neck and relief are preliminary. Retain the complete horn-boss envelope;
// do not reduce the S horn boss to the narrower crank neck width.
SERVO_CRANK_NECK_W_MM=12.0; // retain current XY clearance-safe envelope; thickness carries the stress fallback
THIGH_TO_S_BOSS_DESIGN_CLEARANCE_MM=2.5;
THIGH_RELIEF_ANGLE_EXTRA_RAD=0.05;
module s_horn_thigh_relief() {
 qlo=thigh_min_rad-THIGH_RELIEF_ANGLE_EXTRA_RAD;
 qhi=thigh_max_rad+THIGH_RELIEF_ANGLE_EXTRA_RAD;
 n=ceil((qhi-qlo)/0.01);
 linear_extrude(height=THIGH_PLATE_T_MM+2,center=true)
  for(i=[0:n-1]) let(q1=qlo+(qhi-qlo)*i/n,q2=qlo+(qhi-qlo)*(i+1)/n) hull() {
   for(q=[q1,q2]) rotate((stance_thigh_rad-q)*180/PI)
    translate([S[0],S[1]])
     circle(d=horn_outer_d+2*HORN_FIT_CLEARANCE_MM+2*THIGH_TO_S_BOSS_DESIGN_CLEARANCE_MM+0.04);
  }
}
module thigh() difference() { servo_horn_link(T,K,plate_w,THIGH_PLATE_T_MM); s_horn_thigh_relief(); }
module servo_crank() servo_horn_link(S,C,SERVO_CRANK_NECK_W_MM,SERVO_CRANK_T_MM,false);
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
module shoulder_support_bridge() translate([0,0,SUPPORT_BRIDGE_CENTER_Z_MM]) difference() {
 // Two bearing bosses joined across the T-S span; all shoulder attachment
 // holes are intentionally omitted until the mating Yertle shoulder is measured.
 hull() for(p=[T,S]) translate([p[0],p[1],0])
   cylinder(d=SUPPORT_BEARING_OD_MM+2*SUPPORT_BOSS_WALL_MM,
            h=SUPPORT_PLATE_T_MM,center=true);
 for(p=[T,S]) translate([p[0],p[1],0])
   cylinder(d=SUPPORT_BEARING_OD_MM+SUPPORT_BEARING_POCKET_CLEARANCE_MM,
            h=SUPPORT_PLATE_T_MM+2,center=true);
}
module knee_crank() linkpart(K,P);
KNEE_CRANK_PAIR_GAP_MM=5.5; // align K-P plates to the common outer linkage planes
KNEE_CRANK_PAIR_OFFSET_MM=THIGH_PLATE_T_MM/2+KNEE_CRANK_PAIR_GAP_MM+KNEE_CRANK_T_MM/2;
module knee_crank_pair() {
 translate([0,0,-KNEE_CRANK_PAIR_OFFSET_MM]) knee_crank();
 translate([0,0, KNEE_CRANK_PAIR_OFFSET_MM]) knee_crank();
}
// A-T-B is a single rigid, independently rotating rocker in the D2 model.
// Placeholder outer envelope only: T bearing and axial offsets are unverified.
module rocker() difference() {
 union() { bar(T,A); bar(T,B); }
 for(v=[A,B]) translate([v[0],v[1],0]) cylinder(d=axis_pin_d,h=plate_t+2,center=true);
 translate([T[0],T[1],0]) cylinder(d=rocker_t_bore_d,h=plate_t+2,center=true);
}
module long_link() linkpart(A,P);
module short_link() linkpart(B,C);
SHORT_LINK_PAIR_OFFSET_MM=SERVO_CRANK_T_MM/2+PAIR_AXIAL_CLEARANCE_MM+SHORT_LINK_T_MM/2;
OUTER_LINK_PLANE_OFFSET_MM=SHORT_LINK_PAIR_OFFSET_MM;
module rocker_pair() {
 translate([0,0,-OUTER_LINK_PLANE_OFFSET_MM]) rocker();
 translate([0,0, OUTER_LINK_PLANE_OFFSET_MM]) rocker();
}
module long_link_pair() {
 translate([0,0,-OUTER_LINK_PLANE_OFFSET_MM]) long_link();
 translate([0,0, OUTER_LINK_PLANE_OFFSET_MM]) long_link();
}
module short_link_pair() {
 translate([0,0,-OUTER_LINK_PLANE_OFFSET_MM]) short_link();
 translate([0,0, OUTER_LINK_PLANE_OFFSET_MM]) short_link();
}
module foot() cube([24,18,plate_t],center=true);
if(PART=="preview") {
 if(show_servo_case_envelopes) {
   color([0.25,0.45,1.0,0.35]) { servo_case_proxy(T,0); servo_case_proxy(S,0); }
 }
 // Reference pose only: show the modified thigh and S-C crank profiles.
 // Axial stacks, actual bearings, stops and remaining mechanisms are absent.
 color("silver") { thigh(); bar(K,FOOT,plate_w); }
 color("yellow") servo_crank();
 color("limegreen") short_link_pair();
 color("orange") { rocker_pair(); long_link_pair(); knee_crank_pair(); }
 color("limegreen") for(p=[T,S,K,P,A,B,C]) translate([p[0],p[1],0]) cylinder(d=5,h=plate_t+1,center=true);
 // Both actuator axes are shoulder-fixed: T drives thigh, S drives the D2 knee linkage.
 color("blue") for(p=[T,S]) translate([p[0],p[1],0]) cylinder(d=10,h=plate_t+2,center=true);
 // orange rings are range markers, not validated load-bearing stop faces
 color("orange") for(p=[T,K]) translate([p[0],p[1],0]) difference() {
  cylinder(d=30,h=plate_t,center=true); cylinder(d=18,h=plate_t+2,center=true);
 }
 color("red") translate([FOOT[0],FOOT[1],0]) cylinder(d=12,h=plate_t+1,center=true);
} else if(PART=="shoulder_axis_gauge") shoulder_axis_gauge();
else if(PART=="shoulder_support_bridge") shoulder_support_bridge();
else if(PART=="thigh") thigh();
else if(PART=="servo_crank") servo_crank();
else if(PART=="shin") shin();
else if(PART=="knee_crank") knee_crank();
else if(PART=="knee_crank_pair") knee_crank_pair();
else if(PART=="rocker") rocker();
else if(PART=="rocker_pair") rocker_pair();
else if(PART=="long_link") long_link();
else if(PART=="long_link_pair") long_link_pair();
else if(PART=="short_link") short_link();
else if(PART=="short_link_pair") short_link_pair();
else if(PART=="foot") foot();
