# D2 output-shaft support, fit sensitivity and blind-register review — L

**Status: preliminary design screen only; do not print or order the leg.** L supersedes K's 10 mm S-C crank/z=14 mm stack as the current candidate. The CAD contains a far-side two-bearing bridge envelope, but its mount to the fixed shoulder is not defined, so the real bearing load path is not yet closed. This is not a release-ready shoulder carrier. The measured servo, shoulder and joint interfaces are still required.

## Candidate axial layout

The previous z=14 mm crank/thigh stack leaves a long servo-output cantilever. L keeps the 12 mm in-plane crank width, increases the S-C crank thickness to 15 mm, moves the common central stack to z=17.5 mm, and places the two outer linkage planes symmetrically at z=5 and z=30 mm.

| Part/group | z interval (mm) | Axial centre/plane (mm) | Nearest nominal gap |
|---|---:|---:|---:|
| Existing servo-case end datum | ends at 0 | — | 2.5 mm to near outer links |
| Left rocker, A-P, B-C, K-P plates | 2.5…7.5 | 5.0 | 2.5 mm to S-C crank |
| S-C crank, 12 × 15 mm | 10…25 | 17.5 | 2.5 mm to each outer B-C plane |
| Thigh, 9 mm | 13…22 | 17.5 | 5.5 mm to paired K-P plates |
| Right rocker, A-P, B-C, K-P plates | 27.5…32.5 | 30.0 | 2.5 mm to bearing bridge |
| Two far-side 628/8 bearings and bridge plate | 35…40 | 37.5 | 2.5 mm from outer linkage plates |

An 8 mm smooth extension shaft passes from the servo-output datum through the moving pivot and far bearing. A 25T coupler/standoff drives the S crank and T thigh. The crank's near face is at z=10 mm, so the case-face to crank-face distance is 10 mm. The estimated spacer length is `10.0 - measured output-face projection - 2.5 horn boss - 0.15 seat gap`; 7.35 mm is only the zero-projection placeholder. The C018 shaft projection, the custom spline adapter, axle retention and exact horn orientation have not been measured.

The shoulder-side support concept is a 5 mm PLA+ capsule bridge joining the T and S bearing pockets, with 22.6 mm outside boss width and Ø16.2 mm nominal bearing pockets. It places the bearings on the far side of the 35 mm servo cases. The STEP and current D2 model do not define this C018 bridge's mounting ears, tie members or fastener locations. The bridge is therefore a local support-part candidate only: it is not anchored to the shoulder in the present assembly, and the bearing reactions below are an idealized beam screen rather than a verified physical load path.

## Servo and bearing load screen

The official C018 specification lists a 25T output with 5.9 mm pilot diameter and says the servo uses ball bearings; it does not publish a permissible radial force, output-shaft projection or internal bearing span. The candidate far bearing is SKF W 628/8-2Z (8 mm bore, 16 mm OD, 5 mm width, 715 N basic dynamic and 300 N basic static rating, 3.8 g nominal). These catalog ratings do not certify the printed carrier or servo output shaft.

With the 2.94 N·m stall screen, the previous z=14 mm load plane gives 114.0 N at S. L's revised load plane is z=17.5 mm and the far bearing centre is z=37.5 mm. Assuming the servo's internal bearing reacts at z=0 and the shaft behaves as a simply supported beam:

| Axis | Transverse force | Unsupported moment `F×x` | Peak shaft moment with far bearing | Near/ far radial reactions |
|---|---:|---:|---:|---:|
| S crank | 114.0 N | 1.995 N·m | 1.064 N·m | 60.8 / 53.2 N |
| T thigh | 22.6 N | 0.396 N·m | 0.211 N·m | 12.1 / 10.6 N |

The far bearing reduces the extension shaft's peak bending moment by 46.7% in this model. Its S-axis radial reaction is 53.2 N, about 7.4% of the selected SKF bearing's nominal dynamic rating; the T-axis value is 10.6 N. This is only a catalogue comparison, not a bearing-life or printed-seat check. The 8 mm extension shaft's nominal bending stress at S is 21.17 MPa. This is a steel-shaft calculation with no selected alloy or fatigue allowable; the 20 MPa PLA+ comparison value does not apply to a steel shaft. The model still puts an estimated 60.8 N near-side radial reaction at the C018 support. The output-shaft bending moment itself cannot be resolved from the public specification: if the internal servo bearing reaction line is an unknown `e` mm from the splined output load line, a simple local estimate is `M ≈ 60.8 × e / 1000 = 0.0608e N·m`. Do not treat an example value for `e` as a measured C018 result. A separate bearing-supported axle with a torque-only coupler could further isolate the servo, but its actual mount and coupling are not yet designed.

## Pin-hole clearance asymmetry

The screen treats the two 5 × 12 mm B-C plates as equal axial springs. One plate's hole is 0.10 or 0.20 mm larger in diameter, modeled as an added radial engagement gap of 0.05 or 0.10 mm. Effective PLA+ modulus values 500–2000 MPa are assumptions, not coupon measurements. The resulting load split exceeds 60/40 in all tabulated cases; at the high stiffness cases the tighter side carries 100% until its deflection closes the looser side's gap.

| Extra diameter on one pin hole | Assumed modulus | Tight/loose load split |
|---:|---:|---:|
| 0.10 mm (0.05 mm radial gap) | 500 MPa | 68.1 / 31.9% |
| 0.10 mm (0.05 mm radial gap) | 1000 MPa | 86.2 / 13.8% |
| 0.10 mm (0.05 mm radial gap) | 1500–2000 MPa | 100 / 0% |
| 0.20 mm (0.10 mm radial gap) | 500 MPa | 86.2 / 13.8% |
| 0.20 mm (0.10 mm radial gap) | 1000–2000 MPa | 100 / 0% |

At the 2.94 N·m worst pose, the 12 × 10 mm crank screen rises from 9.156 MPa at ideal 50/50 to 14.571 MPa at one-sided load using K's ±9.5 mm pair planes. L increases the pair plane offset to ±12.5 mm, so the same baseline crank reaches 16.716 MPa in the one-sided scenario. The candidate 12 × 15 mm crank is 6.104 MPa at 50/50 and 9.612 MPa with one-sided load, below the requested 10 MPa homogeneous-beam screen. The margin is only 0.388 MPa and does not include holes, stress concentration, FDM anisotropy, contact, creep or impact.

L keeps the current 12 mm planform and uses the thicker 15 mm crank with symmetric ±12.5 mm linkage planes and 2.5 mm axial gaps. At one-sided 100/0 load, the 15 mm crank is 9.612 MPa in this homogeneous-beam screen, only 0.388 MPa below the 10 MPa target. This is the evaluated thickness alternative for the modeled clearance cases, not a certified FDM strength margin. A wider crank profile is not part of this candidate or its final sweep. `pin_clearance_share_scenarios.csv` records the 50/50, 60/40 and asymmetric stress cases.

| Load split | 12 × 15 mm candidate crank stress screen |
|---:|---:|
| 50 / 50% | 6.104 MPa |
| 60 / 40% | 6.595 MPa |
| 68.1 / 31.9% | 7.092 MPa |
| 86.2 / 13.8% | 8.438 MPa |
| 100 / 0% | 9.612 MPa |

## Blind Ø9 mm register review

The optional blind register is 2.8 mm deep: the 2.5 mm horn boss plus 0.15 mm seat allowance rounded up to 14 layers at 0.2 mm. With the current 15 mm crank it leaves 12.2 mm under the register; the 9 mm thigh retains 6.2 mm. At 0.20 mm per-side hole clearance, the analytical material restored relative to a through-register with 1.2 mm merge channels is about 0.893 cm³ for the crank and 0.458 cm³ for the thigh.

The blind bore still leaves a 0.6 mm web at 0.20 mm per-side clearance and 0.4 mm at 0.30 mm in the shallow pocket zone. Below the 2.8 mm pocket, the register floor restores a continuous backing layer. This makes the blind version reasonable to test as a separate coupon candidate; it does **not** prove that the remaining shallow web can carry the horn load. Keep the SCAD default as through register plus merge channels. The blind/no-channel variant is not released until a matching C018 horn coupon passes the intended load.

## Interference and mass results

`run_supported_sweep.py` evaluates the 304 design poses, and `--stop-boundary` evaluates the 74 stop-boundary poses, with the revised 15 mm crank, ±12.5 mm linkage planes, shaft, far bearings and bridge envelopes as input.

| Sweep | Poses | Pair checks | Overlaps | Gaps below 2 mm | Minimum proxy gap |
|---|---:|---:|---:|---:|---:|
| Design rectangle, thigh −0.05…+0.70 / knee −1.20…−0.30 rad | 304 | 45,600 | 0 | 0 | 2.500 mm |
| Stop boundary, ±0.02 rad outside both limits | 74 | 11,100 | 0 | 0 | 2.412 mm |

The limiting stop sample is thigh −0.07 rad / knee −1.22 rad, servo crank to thigh. These are sampled envelope-proxy results; the CSVs list each checked pair and the intentional coaxial contacts excluded from clearance comparisons. Bearings, shafts, bridge and links are proxies, and the unanchored shoulder mounting, bearing retainers, horn screw stack, cable, actual stop faces and deformation are omitted. This is not a complete 3D assembly check.

The added support estimate is 44.24 g: two assumed steel Ø8 × 41.5 mm shafts (32.75 g), two catalog 628/8 bearings (7.60 g), and one 5 mm solid PLA+ bridge proxy (3.89 g). This excludes the spline adapters, clamps, retainers, shoulder attachment hardware and any servo weight. The 15 mm crank estimate is 8.24 g, up from 5.49 g for the K 10 mm crank. Values are slicer/scale estimates, not measured parts.

| Output | Purpose |
|---|---|
| `support_candidate_inputs.json` | Axial coordinates, bearing, loads and assumptions |
| `run_supported_sweep.py` | Reproducible FreeCAD envelope sweep for design and stop poses |
| `supported_candidate_sweep.csv` / `supported_candidate_summary.json` | 304-pose result |
| `supported_stop_boundary_sweep.csv` / `supported_stop_boundary_summary.json` | 74-pose stop result |
| `calculate_support_sensitivity.py` | Shaft bending, pin-gap sharing, crank stress, blind-register and mass screens |
| `shaft_bending_screen.csv` | Support reactions and beam moments |
| `pin_clearance_load_split.csv`, `pin_clearance_crank_stress.csv`, `pin_clearance_share_scenarios.csv` | Gap/load split and crank stress cases |
| `pin_clearance_60_40_threshold.csv` | Maximum effective stiffness for 60/40 |
| `blind_register_geometry_screen.csv` | Remaining floor/web and recovered volume |
| `support_added_mass_estimate.csv` | Added support mass estimate |

## Reproduction

Run at the repository root:

```bash
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_L/calculate_support_sensitivity.py
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_L/run_supported_sweep.py
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_L/run_supported_sweep.py --stop-boundary
openscad -o /tmp/baekgu_support_bridge_candidate.stl -D 'PART="shoulder_support_bridge"' dev/hardware/d2/prearrival_G/parametric_d2_single_leg.scad
```

The exported support bridge is only a CSG sanity check. It has no measured shoulder mount holes or verified load capacity, and it is not yet tied into the fixed shoulder carrier. Keep printing and ordering on hold pending C018 shaft projection/radial-load data, a closed shoulder-to-bearing load path, bearing-seat fit coupons, printed strength tests and a complete assembly-level CAD check.
