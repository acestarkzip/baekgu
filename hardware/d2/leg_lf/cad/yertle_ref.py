# ruff: noqa: F401,F403,F405,F811
"""Original LF parts moved so the thigh axis T is the origin."""
from lib import *
from paths import WORK
import math
Ty,Tz=None,None
for f in rd(str(WORK/'orig/192.brep')).Faces():
    if f.geomType()=='CYLINDER':
        g=f._geomAdaptor().Cylinder()
        if abs(g.Radius()-12.4)<.05: p=g.Axis().Location();Ty,Tz=p.Y(),p.Z()
def O(i): return rd(str(WORK/f'orig/{i}.brep')).translate(cq.Vector(0,-Ty,-Tz))
