"""BAEKGU Smart Head r0.1: geometry prototype only, not a fitted mount.
Run in an isolated CadQuery environment: python build_head.py
Local axes: +Y faces forward, +Z up. All dimensions mm.
"""
from pathlib import Path
import json
import cadquery as cq

OUT = Path(__file__).resolve().parent / 'generated'
OUT.mkdir(exist_ok=True)

def loft(profiles):
    wires = [cq.Workplane('XY').workplane(offset=z).ellipse(rx, ry).val()
             for z, rx, ry in profiles]
    return cq.Solid.makeLoft(wires, ruled=False)

# Rounded hollow shell with an open bottom; profiles are provisional.
outer = loft([(0,34,26),(8,42,32),(27,44,36),(44,39,31),(56,25,20),(60,8,7)])
inner = loft([(-2,31.5,23.5),(8,39.5,29.5),(27,41.5,33.5),(44,36.5,28.5),(54,22,17),(57,6,5)])
shell = outer.cut(inner)
# Nominal optical opening only, no selected camera or screw pattern.
optical = cq.Solid.makeCylinder(8, 24, cq.Vector(0,22,32), cq.Vector(0,1,0))
shell = shell.cut(optical)

def ear(sign):
    pts = [(sign*x,-8,z) for x,z in [(17,43),(36,41),(36,80),(30,83),(15,54)]]
    wire = cq.Wire.makePolygon([cq.Vector(*p) for p in pts], close=True)
    return cq.Solid.extrudeLinear(wire, [], cq.Vector(0,6,0))

# Fuse ears to shell; re-cut cavity to avoid bulk protruding into interior.
head = shell.fuse(ear(1),ear(-1)).cut(inner).clean()
# Separate, deliberately undrilled envelope coupon. NOT an attachment design.
plate = cq.Workplane('XY').box(80,45,3,centered=(True,True,False)).edges('|Z').fillet(4).val()
plate = plate.translate(cq.Vector(0,0,-10))

shapes = {'head_shell':head, 'mount_envelope_coupon':plate}
report = {}
for name, shape in shapes.items():
    if not shape.isValid() or len(shape.Solids()) != 1 or shape.Volume() <= 0:
        raise RuntimeError(f'Invalid or disconnected solid: {name}')
    bb=shape.BoundingBox()
    report[name]={'valid':True,'solids':len(shape.Solids()),'bbox_mm':[round(v,3) for v in (bb.xlen,bb.ylen,bb.zlen)],'volume_mm3':round(shape.Volume(),2),'solid_PLA_estimate_g':round(shape.Volume()*0.00124,2)}
    cq.exporters.export(shape,str(OUT/(name+'.step')))
    cq.exporters.export(shape,str(OUT/(name+'.stl')),tolerance=0.08,angularTolerance=0.15)
assembly=cq.Assembly(name='BAEKGU_Smart_Head_r0_1')
assembly.add(head,name='head_shell',color=cq.Color(0.94,0.94,0.92))
assembly.add(plate,name='unverified_mount_envelope',color=cq.Color(0.2,0.22,0.25))
assembly.save(str(OUT/'smart_head_preview.step'))
report['limitations']=['No verified body fit, bolt pattern, camera, wall thickness map, printability or load test.','Coupon is a disconnected envelope; not an installable adapter.','PLA estimates exclude camera, wiring, fasteners and print settings.']
(OUT/'geometry_report.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
