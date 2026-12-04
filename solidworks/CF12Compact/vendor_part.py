"""Flatten supplier product hierarchy into one 14-solid STEP for unattended SW import."""
import sys
from pathlib import Path
from OCP.BRep import BRep_Builder
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Compound
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.gp import gp_Pnt
import xml.etree.ElementTree as ET
import numpy as np


def flatten(source, target):
    reader=STEPControl_Reader()
    if reader.ReadFile(str(source))!=IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(source)
    ex=TopExp_Explorer(reader.OneShape(),TopAbs_SOLID)
    compound=TopoDS_Compound()
    builder=BRep_Builder()
    builder.MakeCompound(compound)
    count=0
    while ex.More():
        builder.Add(compound,ex.Current())
        count+=1
        ex.Next()
    if count!=14: raise ValueError(f"Unexpected CF12-6 body count {count}")
    writer=STEPControl_Writer()
    Interface_Static.SetIVal_s("write.step.assembly",0)
    if writer.Transfer(compound,STEPControl_AsIs)!=IFSelect_RetDone or writer.Write(str(target))!=IFSelect_RetDone:
        raise ValueError(target)


if __name__=="__main__":
    if sys.argv[1]=="--braces":
        tree=ET.parse(sys.argv[2])
        for node in tree.findall("part"):
            sections=node.findall("section")
            if not sections:continue
            loft=BRepOffsetAPI_ThruSections(True,True,1e-7)
            for s in sections:
                loop=BRepBuilderAPI_MakePolygon()
                for xyz in np.fromstring(s.text,sep=" ").reshape(-1,3):loop.Add(gp_Pnt(*xyz))
                loop.Close()
                loft.AddWire(loop.Wire())
            loft.Build()
            if not loft.IsDone() or not BRepCheck_Analyzer(loft.Shape()).IsValid():
                raise ValueError(node.get("name"))
            writer=STEPControl_Writer()
            writer.Transfer(loft.Shape(),STEPControl_AsIs)
            if writer.Write(str(Path(sys.argv[3])/(node.get("name")+".step")))!=IFSelect_RetDone:
                raise ValueError(node.get("name"))
    else: flatten(*map(Path,sys.argv[1:]))
