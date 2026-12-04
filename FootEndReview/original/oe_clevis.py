"""Make a bench counterpart for the dual-pin OE foot root and the original Pitch drive axis."""
from pathlib import Path
import math,sys,csv,json
import numpy as np
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(OUT.parent/"cad"))
import design as c

base=c.box(-7,-6.9,3.1,10,7.5,4.8)
hub=c.tube((0,-6.9,0),(0,1,0),4.80,7.50)
root=c.fusion(c.fusion(base,hub),c.box(-3,-6.9,0,6,7.5,5))
for y,depth in [(-6.9,1.62),(-1.22,1.82)]:
 root=c.fusion(root,c.box(-7,y,7.89,10,depth,18.11))
# Nominal 4.02 square socket for a 4.00 square trunnion, local Y.
root=c.cut(root,c.box(-2.01,-7.1,-2.01,4.02,8,4.02))
pins=[]
for z in [14,22]:
 root=c.cut(root,c.tube((-2,-7.01,z),(0,1,0),1.35,8.))
 # Ø2.69 shank, headed pin, with room beyond the far cheek for a positive keeper.
 shank=c.tube((-2,-6.90,z),(0,1,0),1.345,8.75)
 shank=c.fusion(shank,c.tube((-2,-7.49,z),(0,1,0),1.9,.59))
 groove=c.cut(c.tube((-2,.90,z),(0,1,0),1.40,.44),c.tube((-2,.89,z),(0,1,0),1.03,.46))
 pins.append(c.cut(shank,groove))
assert len(c.solids(root))==1 and c.BRepCheck_Analyzer(root).IsValid()
c.write(OUT/"oe_square_clevis.step",root);c.write(OUT/"oe_pins.step",c.group(pins))
s=c.read(OUT/"oe_head_spine.step")
def check(a,b):
 op=c.BRepAlgoAPI_Common(a,b);assert op.IsDone();return abs(c.metrics(op.Shape())[0])
parts=[s,root,*pins]
intersections=[check(a,b) for i,a in enumerate(parts) for b in parts[i+1:]]
assert max(intersections)<1e-6,intersections
head=c.read(OUT/"oe_foot.step")
c.write(OUT/"oe_foot_with_clevis.step",c.group([head,root,*pins]))
assert len(c.solids(c.read(OUT/"oe_foot_with_clevis.step")))==len(c.solids(head))+3
(OUT/"clevis_fit.json").write_text(json.dumps(dict(clevis_mm3=c.metrics(root)[0],pins_mm3=sum(c.metrics(p)[0] for p in pins),root_pairs_common_mm3=intersections,entry_plane_z_mm=8,shaft_axis="original Pitch Y through (0,0,0)",hub_inboard_mm=4.8,web_and_cheek_max_cross_radius_mm=math.hypot(7,6.9),positive_keep_needed="retaining rings to be selected against actual pin groove and press/tool access"),indent=2))
