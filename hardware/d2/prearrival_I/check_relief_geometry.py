#!/usr/bin/env python3
"""Independent OCC checks of the modified proxy and its horn clearance."""
import json
import math
from pathlib import Path

import FreeCAD as App
import numpy as np

import run_relief_sweep as run


def solid(part):
    shape,z=part
    pieces=[face.extrude(App.Vector(0,0,z[1]-z[0])) for face in shape.Faces]
    out=pieces[0].fuse(pieces[1:]).removeSplitter() if len(pieces)>1 else pieces[0]
    out.translate(App.Vector(0,0,z[0]))
    return out


def main():
    cfg=json.loads((Path(__file__).parent/'relief_candidate_input.json').read_text())
    x=np.array(json.loads((run.old.MODEL_DIR/'candidates.json').read_text())['D2'])
    _,thigh=run.prepare_thigh(cfg)
    info=cfg['thigh_relief'];radius=info['servo_horn_outer_diameter_mm']/2+info['horn_fit_clearance_per_side_mm']
    boss=run.old.circle(run.S,radius);gaps=[]
    for q in np.linspace(*info['relief_sweep_joint_range_rad'],171):
        f=thigh.copy();f.rotate(App.Vector(0,0,0),App.Vector(0,0,1),math.degrees(q))
        gaps.append(f.distToShape(boss)[0])
    assert min(gaps)>=info['required_gap_mm']+info['extra_gap_mm']-1e-5,min(gaps)
    # At stance, four prospective M3 clearance holes and the central register
    # must still be inside the proxy footprint after the relief.
    f=thigh.copy();f.rotate(App.Vector(0,0,0),App.Vector(0,0,1),math.degrees(.35))
    holes=[run.old.circle([sx*4.9497474683,sy*4.9497474683],1.7) for sx in (-1,1) for sy in (-1,1)]
    holes.append(run.old.circle([0,0],4.7))
    assert all(abs(f.common(h).Area-h.Area)<1e-5 for h in holes), 'relief affects horn holes'
    for th,kn in [(-.05,-1.2),(0.,-1.2),(.35,-.52),(.70,-.30),(-.07,-1.22)]:
        g=run.moving(cfg,run.poses(x,th,kn),th,thigh)
        for a,b in [('servo_crank','thigh'),('short_link_left','short_link_right'),
                    ('knee_crank_left','thigh'),('rocker_left','rocker_right')]:
            distance,volume=run.old.compare(g[a],g[b]);x3,y3=solid(g[a]),solid(g[b])
            assert abs(distance-x3.distToShape(y3)[0])<1e-6,(th,kn,a,b)
            assert abs(volume-x3.common(y3).Volume)<1e-5,(th,kn,a,b)
    print('OCC 3D comparison passed; 171 boss samples min gap',round(min(gaps),6),'mm; paired axial envelopes and horn-hole footprint intact')


if __name__=='__main__':main()
