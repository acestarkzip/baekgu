"""BAEKGU FAST TRACK: dimensional screen ONLY; never production approval.
Run with FreeCAD Python console (see README). No original file writes.
The gauges are deliberately non-structural. No inferred shaft or hole placement.
"""
import os, sys, csv, hashlib, json, struct, math
from pathlib import Path
import FreeCAD as App
import Part, Mesh, MeshPart

ROOT = Path(os.environ.get("BAEKGU_REPO", Path.home() / "projects/baekgu")).resolve()
OUT = Path(os.environ.get("BAEKGU_FASTTRACK_OUT", Path.home() / "baekgu_runs/fasttrack_fit_check")).resolve()
if ROOT == OUT or ROOT in OUT.parents:
    raise RuntimeError("Choose a fresh output directory outside source repository.")
OUT.mkdir(parents=True, exist_ok=False)
srcs = sorted((ROOT / "design/STL").rglob("*.stl"))
if len(srcs) != 21:
    raise RuntimeError(f"Expected 21 original STL types; got {len(srcs)}")
hashes = {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in srcs}
QTY={
"Top_Shell":1,"Bottom_Shell":1,"Front_Shell":1,"Back_Shell":1,
"Inner_Shoulder_Frame":2,"Outer_Shoulder_Frame":2,"Upper_Shoulder_Frame":2,"Lower_Shoulder_Frame":2,
"Left_Servo_Mount":2,"Right_Servo_Mount":2,"Servo_Mount_Top_Bracket":4,"Side_Body_Beam":2,"Electronics_Mounting_Plate":1,
"Inner_Tibia":4,"Outer_Tibia":4,"Femur":4,"Femur_Servo_Connector":4,"Left_Shoulder":2,"Right_Shoulder":2,"Short_Link":4,"Long_Link":4}
# Use conservative HOLD for all interfaces; cosmetic/remote parts only quote candidates,
# not order until assembly clearance and electronics placement pass.
remote={"Top_Shell","Bottom_Shell","Front_Shell","Back_Shell","Inner_Tibia","Outer_Tibia"}
if set(QTY)!={p.stem for p in srcs}: raise RuntimeError("Unexpected BOM names")
def bbox(s):
    b=s.BoundBox
    return [round(x,6) for x in (b.XLength,b.YLength,b.ZLength)]
rows=[]
for p in srcs:
    mesh=Mesh.Mesh(str(p))
    rows.append({"path":str(p.relative_to(ROOT)), "qty":QTY[p.stem],
         "git_blob_sha":hashlib.sha1(b"blob "+str(p.stat().st_size).encode()+b"\0"+p.read_bytes()).hexdigest(),
         "sha256":hashes[str(p.relative_to(ROOT))], "bbox_mm":bbox(mesh),
         "facets":mesh.CountFacets,"solid":mesh.isSolid(),"volume_mm3":round(mesh.Volume,3),
         "gate":"HOLD_NON_SOLID" if not mesh.isSolid() else "QUOTE_ONLY" if p.stem in remote else "HOLD_INTERFACE"})
with (OUT/"original_stl_inventory.json").open("w") as f:json.dump(rows,f,indent=2)
with (OUT/"original_print_manifest.csv").open("w",newline="") as f:
    w=csv.writer(f);w.writerow(["path","qty","x_mm","y_mm","z_mm","mesh_solid","source_volume_mm3","gate"])
    for r in rows:w.writerow([r["path"],r["qty"],*r["bbox_mm"],r["solid"],r["volume_mm3"],r["gate"]])
# Original inner-frame cross-section, numerically reconstruct line intersections
# directly from STL triangles. Coordinates are the original STL local coordinates.
inner=ROOT/"design/STL/Frame/Inner_Shoulder_Frame.stl"
raw=inner.read_bytes()
def tris_from_binary(data):
    n=struct.unpack_from("<I",data,80)[0]
    if len(data)!=84+50*n: raise RuntimeError("Expected binary STL")
    for i in range(n):
        vals=struct.unpack_from("<12fH",data,84+50*i)
        yield [vals[a:a+3] for a in (3,6,9)]
def plane_segments(tris, axis, level):
    for t in tris:
        h=[]
        for a,b in zip(t,t[1:]+t[:1]):
            if min(a[axis],b[axis]) < level < max(a[axis],b[axis]):
                t0=(level-a[axis])/(b[axis]-a[axis]);h.append(tuple(a[k]+(b[k]-a[k])*t0 for k in range(3)))
        if len(h)==2:yield h
segments=list(plane_segments(tris_from_binary(raw),2,-27.51))
def cross(axis, level):
    vals=[]
    for a,b in segments:
        if min(a[axis],b[axis])<level<max(a[axis],b[axis]):
            t=(level-a[axis])/(b[axis]-a[axis]);vals.append(round(a[1-axis]+(b[1-axis]-a[1-axis])*t,4))
    return sorted(set(vals))
xs=cross(1,60.1);ys=cross(0,-62.0);bolt_slice=cross(0,-64.1)
if len(xs)!=8 or len(ys)!=4 or len(bolt_slice)!=8:raise RuntimeError("Unexpected section intersections")
opening_w=xs[2]-xs[1];opening_l=ys[2]-ys[1]
# Datasheet p6 drawing global body face dimensions, mm. 36.5 is larger
# side-view span, used only for conservative bounding box, not a mating solid.
WIDTH=24.73; LENGTH=45.23; DEPTH=36.5
c=.3
new_l=LENGTH+2*c
cy=(ys[1]+ys[2])/2
ylo=cy-new_l/2; yhi=cy+new_l/2
gap_bottom=ylo-bolt_slice[2];gap_top=bolt_slice[5]-yhi
report={"status":"HOLD_NOT_PRODUCTION","source_stl":"design/STL/Frame/Inner_Shoulder_Frame.stl",
    "section_z_mm":-27.51,"width_scan_y_mm":60.1,"width_crosses_x_mm":xs,
    "length_scan_x_mm":-62.0,"length_crosses_y_mm":ys,"near_hole_scan_x_mm":-64.1,
    "near_hole_crosses_y_mm":bolt_slice,"opening_width_mm":round(opening_w,4),
    "opening_main_length_mm":round(opening_l,4),"servo_drawing_width_mm":WIDTH,
    "servo_drawing_length_mm":LENGTH,"servo_conservative_depth_mm":DEPTH,
    "nominal_width_shortfall_mm":round(WIDTH-opening_w,4),
    "nominal_length_shortfall_mm":round(LENGTH-opening_l,4),
    "trial_per_side_clearance_mm":c,"trial_pocket_mm":[WIDTH+2*c,new_l],
    "trial_pocket_to_near_hole_edge_y_gap_at_sample_x_mm":[round(gap_bottom,4),round(gap_top,4)],
    "warning":"Hypothetical centered enlargement consumes most measured ligament near bolt hole; scan is not global min distance, not a strength result. DO NOT CUT/PRINT ORIGINAL FRAME AS ADAPTER."}
(OUT/"mount_section_screen.json").write_text(json.dumps(report,indent=2)+"\n")
# Parametric FreeCAD model: only nonstructural tolerance test coupons.
doc=App.newDocument("BAEKGU_FASTTRACK_FIT_CHECK_ONLY")
def add_box(name,x,y,z):
    obj=doc.addObject("Part::Box",name);obj.Length=x;obj.Width=y;obj.Height=z;return obj
def export_shape(obj,base, export_stl=True):
    doc.recompute();shape=obj.Shape
    if not shape.isValid() or len(shape.Solids)!=1:raise RuntimeError(f"Invalid solid {base}")
    step=OUT/(base+".step");shape.exportStep(str(step))
    # Verify STEP round trip and shape validity
    rt=Part.read(str(step))
    if not rt.isValid() or len(rt.Solids)!=1: raise RuntimeError("STEP roundtrip invalid")
    if not math.isclose(rt.Volume,shape.Volume,rel_tol=1e-7,abs_tol=1e-5):raise RuntimeError("STEP volume drift")
    check={"step":step.name,"step_roundtrip_valid":True,"bbox_mm":bbox(shape),"volume_mm3":round(shape.Volume,6)}
    if export_stl:
        stl=OUT/(base+".stl");mesh=MeshPart.meshFromShape(Shape=shape,LinearDeflection=.05,AngularDeflection=.1,Relative=False)
        if not mesh.isSolid():raise RuntimeError(f"Generated coupon not watertight: {base}")
        mesh.write(str(stl))
        rtmesh=Mesh.Mesh(str(stl))
        if not rtmesh.isSolid() or not math.isclose(rtmesh.Volume,shape.Volume,rel_tol=1e-5,abs_tol=1e-4):
            raise RuntimeError("STL roundtrip invalid")
        check.update(stl=stl.name,stl_roundtrip_solid=True,stl_facets=rtmesh.CountFacets)
    return check
env=add_box("ConservativeEnvelope",LENGTH,WIDTH,DEPTH)
env.Label="C018 conservative envelope – NOT a detailed motor model"
checks=[export_shape(env,"REFERENCE_ONLY_C018_envelope",False)]
# Axis convention local X length/Y width; no mounting screw or spline modeled.
for n,clear in enumerate((.20,.30,.50),start=1):
    # Separate in document, export each solid in its local position (CAD placements are for display).
    l=LENGTH+2*clear;w=WIDTH+2*clear;wall=5;th=4
    outer=add_box("Gauge%dOuter"%n,l+2*wall,w+2*wall,th)
    bore=add_box("Gauge%dBore"%n,l,w,th+2)
    bore.Placement.Base=App.Vector(wall,wall,-1)
    cut=doc.addObject("Part::Cut","Gauge%d"%n);cut.Base=outer;cut.Tool=bore
    cut.Label=f"NON-STRUCTURAL ONLY - clearance {clear:.2f} mm/side"
    doc.recompute()
    cinfo=export_shape(cut,"TEST_ONLY_C018_clearance_"+format(clear,".2f").replace(".","p")+"mm")
    cinfo.update(clearance_per_side_mm=clear,pocket_mm=[l,w],material_gate="shop must confirm coupon tolerance")
    checks.append(cinfo)
    # Move objects together only after export so all STL files are local.
    shift=App.Vector(0,(n)*45,0)
    outer.Placement.Base=shift;bore.Placement.Base=App.Vector(wall,wall,-1)+shift
    if getattr(App,"GuiUp",False):
        outer.ViewObject.Visibility=False;bore.ViewObject.Visibility=False
doc.recompute()
doc.saveAs(str(OUT/"FIT_CHECK_ONLY_C018.FCStd"))
App.closeDocument(doc.Name)
reopen=App.openDocument(str(OUT/"FIT_CHECK_ONLY_C018.FCStd"));reopen.recompute()
for name in ["ConservativeEnvelope","Gauge1","Gauge2","Gauge3"]:
    s=reopen.getObject(name).Shape
    if not s.isValid() or len(s.Solids)!=1: raise RuntimeError("FCStd roundtrip invalid")
App.closeDocument(reopen.Name)
for p in srcs:
    if hashes[str(p.relative_to(ROOT))]!=hashlib.sha256(p.read_bytes()).hexdigest():raise RuntimeError("Original source changed")
(OUT/"fit_check_result.json").write_text(json.dumps({"release_status":"HOLD_NOT_PRODUCTION","source_file_count":len(rows),
    "total_original_bom_quantity":sum(r["qty"] for r in rows),
    "source_mesh_solid_count":sum(r["solid"] for r in rows),"source_unchanged":True,"FCStd_roundtrip_valid":True,
    "checks":checks,"full_assembly_fit":"NOT_RUN","physical_test":"NOT_RUN","stock_12_or_14":"UNCONFIRMED"},indent=2)+"\n")
print("FIT CHECK COMPLETE - HOLD NOT PRODUCTION",OUT)
