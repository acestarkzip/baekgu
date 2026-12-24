// BAEKGU D2 / LF — STS3215-C018 Accessory 1 horn interface fit coupons
// Non-load-bearing fit specimens. Dimensions in mm.

$fn = 96;

// Reference geometry carried over from the user-confirmed v0.2 design.
horn_outer_d = 19.95;
flange_t = 2.5;
center_boss_d = 9.0;
bolt_circle_d = 14.0;
m3_nominal_d = 3.0;
hole_xy = 4.9497474683;        // sqrt((14/2)^2 / 2), square rotated 45 degrees

// Per-side fit clearance: C010=0.10, C020=0.20, C030=0.30 mm.
fit_gap = [0.10, 0.20, 0.30];
variant = -1;                  // -1 = three-coupon layout; 0/1/2 = individual coupon

// v0.3: 3.0 mm support floor; engraved 10 / 20 / 30 marks identify clearance.
body_d = 26.0;
floor_t = 3.0;
axial_gap = 0.15;
pocket_depth = flange_t + axial_gap;
body_h = floor_t + pocket_depth;
label_size = 2.35;
label_depth = 0.35;

assert(body_d >= horn_outer_d + 5.0, "Keep at least 2.5 mm outer wall around the horn seat.");
assert(variant == -1 || (variant >= 0 && variant <= 2), "variant must be -1, 0, or 1, or 2.");

module coupon(g, label) {
    difference() {
        cylinder(d=body_d, h=body_h);

        // Circular seat for the horn flange.
        translate([0, 0, floor_t])
            cylinder(d=horn_outer_d + 2*g, h=pocket_depth + 0.02);

        // Center relief and four M3 pass holes remain through-holes.
        translate([0, 0, -0.01])
            cylinder(d=center_boss_d + 2*g, h=body_h + 0.02);
        for (sx=[-1,1], sy=[-1,1])
            translate([sx*hole_xy, sy*hole_xy, -0.01])
                cylinder(d=m3_nominal_d + 2*g, h=body_h + 0.02);

        // Engraved label on the outer rim, clear of the horn seat and holes.
        translate([0, -11.55, body_h - label_depth])
            linear_extrude(height=label_depth + 0.02)
                text(str(label), size=label_size, halign="center", valign="center",
                     font="Liberation Sans:style=Bold");
    }
}

if (variant < 0) {
    for (i=[0:2])
        translate([i*(body_d+3), 0, 0]) coupon(fit_gap[i], (i+1)*10);
} else {
    coupon(fit_gap[variant], (variant+1)*10);
}
