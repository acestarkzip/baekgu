# ruff: noqa: F401,F403,F405,F811
"""1) Split the original Yertle assembly STEP into one BREP per part (index printed)."""
from paths import *
import cadquery as cq,time
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence,TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound
import os
t=time.time()
doc=TDocStd_Document(TCollection_ExtendedString("x"))
r=STEPCAFControl_Reader();r.SetNameMode(True)
r.ReadFile(str(YERTLE_STEP));r.Transfer(doc)
print("read",time.time()-t)
st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def nm(l):
    a=TDataStd_Name()
    return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),a) else '?'
out=[]
def walk(l,loc,path):
    ref=TDF_Label()
    here=loc
    if st.IsReference_s(l):
        here=loc.Multiplied(st.GetLocation_s(l)); st.GetReferredShape_s(l,ref); l2=ref
    else: l2=l
    n2=nm(l2)
    if st.IsAssembly_s(l2):
        s=TDF_LabelSequence();st.GetComponents_s(l2,s)
        for i in range(1,s.Length()+1): walk(s.Value(i),here,path+[n2])
    else:
        sh=st.GetShape_s(l2).Moved(here); out.append(('/'.join(path+[n2]),sh))
s=TDF_LabelSequence();st.GetFreeShapes(s)
for i in range(1,s.Length()+1): walk(s.Value(i),TopLoc_Location(),[])
os.makedirs(WORK/'orig',exist_ok=True)
rows=[]
for i,(n,sh) in enumerate(out):
    c=cq.Shape.cast(sh)
    try: b=c.BoundingBox()
    except Exception: continue
    BRepTools.Write_s(sh,str(WORK/f'orig/{i}.brep'))
    rows.append((i,n,b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax,c.Volume()))
for r in rows:
    if 'RPi4' in r[1] or 'PCA9685' in r[1]: continue
    print(r[0],r[1][-60:],*['%.1f'%v for v in r[2:]])
print(time.time()-t)
