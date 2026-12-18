"""Read-only full assembly inventory, in FreeCAD Python console. No fit PASS."""
import FreeCAD as App, Part
import os, json, hashlib
from pathlib import Path
root=Path(os.environ["BAEKGU_REPO"]).resolve()
src=root/"design/CAD/Yertle_Single_v2.step"
out=Path(os.environ["BAEKGU_STEP_REPORT"]).expanduser().resolve()
if out==root or root in out.parents:raise RuntimeError("external output required")
before=hashlib.sha256(src.read_bytes()).hexdigest()
def v(a):return [a.x,a.y,a.z]
def bb(s):
 b=s.BoundBox
 return {"min_mm":[b.XMin,b.YMin,b.ZMin],"max_mm":[b.XMax,b.YMax,b.ZMax],"extent_mm":[b.XLength,b.YLength,b.ZLength]}
shape=Part.read(str(src));rows=[]
for i,s in enumerate(shape.Solids,1):
 cs=[]
 for j,f in enumerate(s.Faces,1):
  c=f.Surface
  if isinstance(c,Part.Cylinder):
   cs.append(dict(face=j,radius_mm=c.Radius,axis=v(c.Axis),axis_point_mm=v(c.Center),face_bbox=bb(f)))
 rows.append(dict(solid=i,valid=s.isValid(),bbox=bb(s),volume_mm3=s.Volume,center_mm=v(s.CenterOfMass),cylinders=cs))
if before!=hashlib.sha256(src.read_bytes()).hexdigest():raise RuntimeError("source changed")
out.parent.mkdir(parents=True,exist_ok=True)
with out.open("x") as f:json.dump(dict(status="INVENTORY_ONLY_NO_FIT",source=src.name,sha256=before,assembly_bbox=bb(shape),solid_count=len(rows),solids=rows),f,indent=2)
print("Full STEP inventory only:",out)
