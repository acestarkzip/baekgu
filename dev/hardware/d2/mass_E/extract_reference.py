"""FreeCAD CAD geometric-property extraction. Run from project scratch root.
PYTHONPATH=/usr/lib/freecad/lib /usr/bin/python3 work/mass_E/extract_reference.py
Reference geometry only, not the D2 final assembly.
"""
import FreeCAD as App, Part, csv, json
from pathlib import Path
out=Path(__file__).parent
d=App.openDocument('work/original_import.FCStd')
b=App.openDocument('work/holder_B/BAEKGU_C018_holder_B_review.FCStd')
def shape(o):
 s=o.Shape.copy();s.Placement=o.getGlobalPlacement().multiply(o.Placement.inverse()).multiply(s.Placement);return s
def prop(o,source,body_hint,scope):
 s=shape(o);solids=s.Solids;v=sum(q.Volume for q in solids)
 c=sum((q.CenterOfMass*q.Volume for q in solids),App.Vector())/v
 M=[[0.0]*3 for _ in range(3)]
 for q in solids:
  r=q.CenterOfMass-c; xyz=[r.x,r.y,r.z];mm=q.MatrixOfInertia
  for i in range(3):
   for j in range(3):
    M[i][j]+=getattr(mm,f"A{i+1}{j+1}")+q.Volume*((r.Length**2 if i==j else 0)-xyz[i]*xyz[j])
 # I is volumetric inertia about geometric COM (unit density), CAD axes.
 return [source,scope,o.Name,o.Label,body_hint,len(s.Solids),v,c.x,c.y,c.z,M[0][0],M[1][1],M[2][2],M[0][1],M[0][2],M[1][2]]
rows=[]
# Leaf solids, deliberately selected for original reference: not sum to whole robot.
for group in ['Shell','Circuitry','frame','br_leg_assem_v41','leg_v47','bl_leg_assem_servoholder_Bearing_right_v8','servo_holder3_right_v7','femur_right_v21','servo_arm_mod_right_v21__1_','_8mm_link_rod_v8','link_rod_v22','tibia_right_v102','Outer_Shoulder_v9']:
 for o in d.getObject(group).Group:
  if hasattr(o,'Group') and o.Group:continue
  if not hasattr(o,'Shape') or o.Shape.isNull() or o.Shape.Volume<=0:continue
  rows.append(prop(o,'Yertle_original','UNASSIGNED',group))
# B draft only; no final D2 geometry; do not include reference duplicates.
for n in ['HolderBody','Cap0','Cap1']:
 o=b.getObject(n)
 if o:rows.append(prop(o,'B_NONLOAD_concept','UNASSIGNED','B_draft'))
cols=['source','scope','object_name','label','urdf_owner','solid_count','volume_mm3','cad_com_x_mm','cad_com_y_mm','cad_com_z_mm','unit_density_Ixx_mm5','unit_density_Iyy_mm5','unit_density_Izz_mm5','unit_density_Ixy_mm5','unit_density_Ixz_mm5','unit_density_Iyz_mm5']
with (out/'cad_reference_geometry.csv').open('w') as f:
 w=csv.writer(f);w.writerow(cols);w.writerows(rows)
print('rows',len(rows),'B',[(r[2],r[6]) for r in rows if r[0]=='B_NONLOAD_concept'])
