# ruff: noqa: F401,F403,F405,F811
import cadquery as cq
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
def rd(p):
    s=TopoDS_Shape();BRepTools.Read_s(s,p,BRep_Builder());return cq.Shape.cast(s)
