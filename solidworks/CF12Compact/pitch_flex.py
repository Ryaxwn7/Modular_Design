"""Constant-length rolling flex loop at Pitch and a native neutral routing review."""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import fcl
import numpy as np
import layout
from layout import FRAMES, HERE, OPTIONS, PITCH, part, rz, use
from native_study import Scene, gap, move, table


def trace(angle):
    r,R=6.,15.
    alpha=np.deg2rad(angle)
    beta=np.deg2rad(120)+r/(R+r)*alpha
    unit=lambda a:np.column_stack((np.cos(a),np.sin(a)))
    u=unit(np.array([beta]))[0];t=np.array([-u[1],u[0]])
    outer=R*unit(np.linspace(0,beta,91))
    turn=np.linspace(0,np.pi,61)
    midway=(r+R)/2*u+(R-r)/2*(np.cos(turn)[:,None]*u+np.sin(turn)[:,None]*t)
    inner=r*unit(np.linspace(beta,alpha,91))
    return np.vstack((outer,midway[1:],inner[1:]))


def main(folder):
    v="B";s=Scene(folder,v)
    y=-28.5
    # Whole disk includes every bend position, the strip thickness and routing tolerance.
    reserve=fcl.CollisionObject(fcl.Cylinder(15.25,3))
    env=s.object(lambda n,k:not n.startswith(("CC_B_carrier-","CC_Distal-")))
    gaps=[]
    for i,F in enumerate(FRAMES):
        worst=(1e6,0);pivot=F[:,2]*(sum(OPTIONS[v])+17)
        for a in range(360):
            R=F@rz(a)
            move(reserve,R@PITCH,pivot+R@[0,y,0])
            worst=min(worst,(gap(reserve,env),a))
        gaps.append([i+1,*worst,worst[0]-2*(abs(y)+1.5+15.25)*np.sin(np.deg2rad(.25))-.2])
    table(HERE/"flex_clearance.csv","leg closest_mm yaw_deg interpolation_and_size_bound_mm".split(),gaps)
    vertices=np.vstack([(x[2]-s.pivot)@s.F for x in s.leaves if x[0].startswith(("CC_B_carrier-","CC_Distal-"))])
    axial=vertices[:,1].min()-(y+1.5)
    paths=[trace(a) for a in range(-109,110)]
    lengths=np.array([np.linalg.norm(np.diff(p,axis=0),axis=1).sum() for p in paths])
    exact=21*np.deg2rad(120)+4.5*np.pi
    if max(abs(lengths-exact))>.02 or axial<.2 or min(r[-1] for r in gaps)<=0:raise ValueError("Flex route envelope failed")
    metrics={"width_mm":2.5,"thickness_mm":.15,"inner_track_mm":6,"outer_track_mm":15,
             "reverse_bend_radius_mm":4.5,"theoretical_length_mm":exact,"max_polyline_length_error_mm":max(abs(lengths-exact)),
             "axial_gap_to_articulated_material_mm":axial,"pitch_interval_deg":[-109,109]}
    (HERE/"flex_geometry.json").write_text(json.dumps(metrics,indent=2)+"\n")
    layout.root=ET.Element("layout",servo="unused",audit="flex_native_check.csv")
    line=trace(0)
    # Small chordal facets keep the strip a native, editable extrusion.
    tangent=np.gradient(line,axis=0);normal=tangent[:,[1,0]]*[-1,1]
    normal/=np.linalg.norm(normal,axis=1)[:,None]
    boundary=np.vstack((line+.075*normal,(line-.075*normal)[::-1]))
    part("Pitch_flex_neutral",2.5,[("polygon",boundary.ravel())],".78 .42 .1")
    group=layout.assembly("B_Flex_review")
    use(group,"B_Layout.SLDASM",label="Layout",ref="Neutral")
    use(group,"Pitch_flex_neutral",R=s.F@PITCH,t=s.pivot+s.F@[0,y-1.25,0])
    ET.indent(layout.root)
    ET.ElementTree(layout.root).write(HERE/"flex_layout.xml",encoding="utf-8",xml_declaration=True)


if __name__=="__main__":main(Path(sys.argv[1]))
