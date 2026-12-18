"""Run from the FreeCAD Python console; read-only STEP geometry inventory.
Reports candidates, not verified mounting holes or linkage ratios.
Set BAEKGU_REPO / BAEKGU_CAD_REPORT in environment or use defaults below.
"""
import FreeCAD as App
import Part
import json
import os
import hashlib
from pathlib import Path
repo=Path(os.environ.get("BAEKGU_REPO",str(Path.home()/"projects/baekgu"))).resolve()
out=Path(os.environ.get("BAEKGU_CAD_REPORT",str(Path.home()/"baekgu_runs/cad_v03_inventory.json"))).resolve()
src=repo/"design/CAD/Yertle_Single_v2.step"
if out==repo or repo in out.parents or out.exists():
    raise ValueError("Choose a new external report path")
before=hashlib.sha256(src.read_bytes()).hexdigest()
shape=Part.read(str(src))
def vec(v):return [v.x,v.y,v.z]
def bbox(s):
    b=s.BoundBox
    return {"min_mm":[b.XMin,b.YMin,b.ZMin],"max_mm":[b.XMax,b.YMax,b.ZMax],"size_mm":[b.XLength,b.YLength,b.ZLength]}
solids=[]
for i,s in enumerate(shape.Solids):
    cylinders=[]
    for j,f in enumerate(s.Faces):
        surface=f.Surface
        if isinstance(surface,Part.Cylinder):
            cylinders.append({"face":j+1,"radius_mm":surface.Radius,"axis":vec(surface.Axis),"axis_point_mm":vec(surface.Center),"face_bbox":bbox(f)})
    solids.append({"solid":i+1,"bbox":bbox(s),"center_mm":vec(s.CenterOfMass),"volume_mm3":s.Volume,"cylindrical_faces":cylinders})
report={"source":str(src),"sha256":before,"assembly_bbox":bbox(shape),"solid_count":len(solids),"solids":solids,
"status":"INVENTORY_ONLY","mount_fit":"NOT_VERIFIED","notes":"Axis-aligned boxes may be rotated; cylinders include external shafts and holes. Need named part/datum mapping, candidate CAD and interference checks. No physical gear ratio inferred."}
if hashlib.sha256(src.read_bytes()).hexdigest()!=before:raise RuntimeError("Source changed")
out.parent.mkdir(parents=True,exist_ok=True)
with out.open("x") as f:json.dump(report,f,indent=2)
print("CAD_INVENTORY",out,len(solids),"solids; fit NOT_VERIFIED")
