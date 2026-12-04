"""Generate the motor, compound train, lift cam, ejector and mounting bracket in Pitch mm."""
import argparse
import csv
import math
import shutil
import sys
from pathlib import Path

import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe, BRepOffsetAPI_ThruSections
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism, BRepPrimAPI_MakeSphere
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.gp import gp_Pnt, gp_Vec, gp_Ax2, gp_Dir, gp_Circ
from OCP.TColgp import TColgp_HArray1OfPnt
from OCP.GeomAPI import GeomAPI_Interpolate
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'Geometry'))
from build_heads import FACE, cylinder, combine, disk, ring, sector, rz, xy, metrics, placed, write_step, block

TURN=56.
C=np.array(xy(4.5,12))
M=C+np.array(xy(2.88,45))
S=np.array(xy(.90,60))
PHASE=math.degrees(math.atan2(*(M-C)[::-1]))
parts={}

def moved(s,dx=0,dy=0,dz=0):
    return placed(s,np.eye(3),np.array([dx,dy,dz]))

def fuse(*shapes):
    a,*others=shapes
    for b in others:a=combine(a,b)
    return a

def sub(a,*shapes):
    for b in shapes:a=combine(a,b,cut=True)
    return a

def poly(points):
    w=BRepBuilderAPI_MakePolygon()
    for p in points:w.Add(gp_Pnt(*map(float,p)))
    w.Close()
    return w.Wire()

def prism(points,z0,z1):
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly([(*p,z0) for p in points])).Face(),gp_Vec(0,0,z1-z0)).Shape()

def loft(sections):
    b=BRepOffsetAPI_ThruSections(True,True,1e-7)
    for profile in sections:b.AddWire(poly(profile))
    b.Build()
    if not b.IsDone():raise ValueError("cam loft failed")
    return b.Shape()

def polar_profile(r0,r1,angles,low,high):
    return loft([[(*xy(r,ang),z) for r,z in ((r0,low(ang)),(r1,low(ang)),(r1,high(ang)),(r0,high(ang)))] for ang in angles])

def tooth_teeth(n,m,interior,phase,indices,profile=None):
    r=n*m/2;phi=math.radians(20);rb=r*math.cos(phi)
    def involute(rr):
        u=math.acos(min(1.,rb/rr));return math.tan(u)-u
    # Short addenda on the twelve-tooth pinions leave stock above the shaft bore.
    addendum,dedendum,flank=profile or (.72,1.12 if interior else 1.10,.009)
    root=r+m*(dedendum if interior else -dedendum)
    tip=r+m*(-addendum if interior else addendum)
    radii=np.linspace(root,tip,6)
    def half(rr):return math.pi/(2*n)+(1 if interior else -1)*(involute(rr)-involute(r))-flank/r
    if half(tip)<=0:raise ValueError("Tooth tip vanishes at the specified addendum")
    outline=[]
    for tooth in indices:
        a=phase+360*tooth/n
        outline.extend(xy(rr,a-math.degrees(half(rr))) for rr in radii)
        outline.extend(xy(rr,a+math.degrees(half(rr))) for rr in reversed(radii))
    return outline

def external(n,m,phase,z0,z1,pos,bore,profile=None):
    gear=prism(tooth_teeth(n,m,False,phase,range(n),profile),z0,z1)
    return moved(sub(gear,disk(bore,z0-.1,z1+.1)),*pos)

def beam(start,end,r):
    a=np.array(start);v=np.array(end)-a
    return cylinder(tuple(a),tuple(v/np.linalg.norm(v)),r,np.linalg.norm(v))

def plate_link(start,end,r,z0,z1):
    a=np.array(start);b=np.array(end);n=(b-a)/np.linalg.norm(b-a);n=np.array([-n[1],n[0]])*r
    return fuse(prism([a+n,a-n,b-n,b+n],z0,z1),disk(r,z0,z1,a),disk(r,z0,z1,b))

def annulus_at(center,ri,ro,z0,z1):
    return moved(ring(ri,ro,z0,z1),*center)

def add(name,shape,group,material):
    parts[name]=(shape,group,material)

def spring_wire(cx,cy,z0,z1):
    rad=.475;turns=4;diam=.10
    ts=np.linspace(0,turns*2*math.pi,65)
    pts=TColgp_HArray1OfPnt(1,len(ts))
    for i,t in enumerate(ts,1):pts.SetValue(i,gp_Pnt(cx+rad*math.cos(t),cy+rad*math.sin(t),z0+(z1-z0)*t/ts[-1]))
    interp=GeomAPI_Interpolate(pts,False,1e-7);interp.Perform()
    edge=BRepBuilderAPI_MakeEdge(interp.Curve()).Edge()
    circ=gp_Circ(gp_Ax2(pts.Value(1),gp_Dir(0,rad,(z1-z0)/ts[-1])),diam/2)
    profile=BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circ).Edge()).Wire()
    return BRepOffsetAPI_MakePipe(BRepBuilderAPI_MakeWire(edge).Wire(),BRepBuilderAPI_MakeFace(profile).Face()).Shape()

def detent_leaf(loaded,thickness):
    anchor=np.array(xy(5.94,96))
    contact=np.array(xy(5.94,66))
    vec=contact-anchor
    normal=np.array([-vec[1],vec[0]])/np.linalg.norm(vec)*.24
    tip_z=-4.56-(.08 if loaded else 0.)
    sections=[]
    for u in np.linspace(0,1,7):
        center=anchor+u*vec
        free=max(0.,(u-.2)/.8)
        delta=(tip_z+4.56)*(.5*free**2*(3-free))
        bottom=-4.76+delta
        sections.append([(*(center+n),z) for n,z in ((normal,bottom),(-normal,bottom),
                            (-normal,bottom+thickness),(normal,bottom+thickness))])
    ball=BRepPrimAPI_MakeSphere(gp_Pnt(*contact,tip_z),.29).Shape()
    return fuse(loft(sections),ball)


def generate(cut_rivet_bores=True,gearset=(12,36,.12,12,72,.15),compound_hub_radius=.65,profiles=None):
    motor_teeth,wheel_teeth,first_module,planet_teeth,sector_teeth,second_module=gearset
    profiles=profiles or {}
    if (abs(first_module*(motor_teeth+wheel_teeth)/2-2.88)>1e-7 or
        abs(second_module*(sector_teeth-planet_teeth)/2-4.5)>1e-7):
        raise ValueError("Gear centers no longer match the motor carrier")
    cam=ring(5.655,6.375,-1.77,-.737)
    cam=sub(cam,ring(6.16,6.42,-1.00,-.68))
    for p in (-10,110,230):
        angles=np.r_[np.linspace(-2,0,2,endpoint=False),np.unique(np.r_[np.linspace(0,30,16),5]),np.linspace(32,77,15)]
        def h(a):return -1.59+.7*np.clip((30-a+p)/30,0,1)
        void=polar_profile(5.55,6.40,angles+p,lambda a:h(a)-.164,lambda a:h(a)+.164+.145*np.clip((5-abs(a-p))/3,0,1))
        cam=sub(cam,void)
    # The three tray wings rotate relative to the cam and rise by up to 0.83 mm.
    # For each local angle, remove only the band swept by the wing plus clearance.
    for phase in (0,120,240):
        angular=np.unique(np.r_[np.linspace(-45.75,62.75,111),-15.75,-14.0,-8.0,17.75])
        def wing_lower(a):
            rel=a-phase
            return -1.765 + .70*np.clip((-15.75-rel)/30,0,1) - .083
        def wing_upper(a):
            rel=a-phase
            lift=.70*np.clip((17.75-rel)/30,0,1)
            float_up=.13*np.clip((-8.0-rel)/6,0,1)
            return -1.425+lift+float_up+.085
        sections=[]
        for a in angular+phase:
            low,high=wing_lower(a),wing_upper(a)
            # Radius-dependent relief also clears the swept three-dimensional hook fillet.
            profile=((5.51,low),(6.088,low),(6.088,high),(5.852,high),(5.852,high+.020),
                     (5.795,high+.020),(5.795,high+.062),(5.740,high+.062),(5.740,high+.113),
                     (5.705,high+.113),(5.705,high+.19),(5.668,high+.19),(5.668,.11),(5.51,.11))
            sections.append([(*xy(r,a),z) for r,z in profile])
        cam=sub(cam,loft(sections))
    for phase in (0,120,240):
        cam=sub(cam,sector(5.50,5.82,-.860,-.720,phase-46.82,phase-45.45))
    # Continuous two-sided thrust collar sits between the outer housing shoulders.
    cam=fuse(cam,ring(6.29,6.375,-1.786,-.981))
    for angle in (20,140,260):
        direction=xy(1,angle)
        cam=sub(cam,cylinder((*xy(6.24,angle),-1.59),(*direction,0),.154,.20))
    ring_phase=12+180/sector_teeth
    indices=range(round((-50.5-ring_phase)*sector_teeth/360),round((74.5-ring_phase)*sector_teeth/360)+1)
    teeth=tooth_teeth(sector_teeth,second_module,True,ring_phase,indices,profiles.get("ring"))
    sector_points=teeth+[xy(6.30,a) for a in np.linspace(77.1,-52.9,52)]
    train=fuse(prism(sector_points,-4.35,-3.80),sector(5.59,6.30,-4.35,-3.80,66,79))
    # Fit the two modules from opposite sides of the back plate, then axial-rivet the pins.
    # Both sockets are on uninterrupted cam-ring material outside the follower slot.
    for i,a in enumerate((71,311),1):
        p=xy(5.895,a)
        cam=sub(cam,disk(.215,-1.81,-1.001,p))
        if cut_rivet_bores:
            cam=sub(cam,disk(.195,-1.81,-.69,p))
        train=sub(train,disk(.215,-4.39,-3.77,p))
        add(f"cam_rivet_{i}",fuse(disk(.21,-4.35,-1.015,p),disk(.19,-1.025,-.737,p)),"drive","steel")
    add("follower_cam_ring",cam,"drive","steel")
    def travel(a):
        rad=math.radians
        return .30*rad(np.clip(a-3,0,15))+.52*rad(np.clip(a-18,0,16))+.78*rad(np.clip(a-34,0,11))
    # The fixed follower is at 60 deg. Positive locking travel sits on the low cam land.
    from build_heads import eject_lift
    # Generate the lower envelope of the radial roller, including its finite radius.
    roller_radius=.325
    sample=np.arange(-40,141.001,.045)
    height=np.array([-3.80+roller_radius+eject_lift(60-a) for a in sample])
    ramp_sections=[]
    for ang in np.arange(-3,111.01,1.):
        top=[]
        for radius in np.linspace(.63,1.17,6):
            off=radius*np.sin(np.radians(ang-sample))
            ok=(abs(off)<=roller_radius)&(abs(ang-sample)<40)
            z=np.min(height[ok]-np.sqrt(roller_radius**2-off[ok]**2))-.002
            top.append((*xy(radius,ang),z))
        ramp_sections.append([(*xy(.63,ang),-4.35),(*xy(1.17,ang),-4.35)]+top[::-1])
    ramp=loft(ramp_sections)
    bridge=sector(.98,5.96,-4.34,-4.01,74,83)
    train=fuse(train,bridge,ramp)
    # Detent seats on the rear face at 0 and full lock.
    for a in (66,66-TURN):train=sub(train,BRepPrimAPI_MakeSphere(gp_Pnt(*xy(5.94,a),-4.56),.29).Shape())
    # Dogleg below the rear bushing attaches the shaft to the inside of the ejector cam.
    shaft=disk(.27,-4.60,-3.69)
    ankle=disk(.52,-4.67,-4.396)
    riser=ring(.428,.520,-4.665,-4.07)
    top_arm=sector(.443,.845,-4.340,-4.070,5,103)
    train=fuse(train,top_arm,riser,ankle,shaft)
    sleeve=annulus_at((0,0),.280,.390,-4.36,-2.658)
    sleeve=fuse(sleeve,annulus_at((0,0),.280,.445,-3.280,-3.15))
    sleeve=sub(sleeve,disk(.308,-3.790,-2.62))
    sleeve=sub(sleeve,disk(.610,-3.33,-2.64,S))
    add("rear_drive_bush",sleeve,"fixed","bronze")
    add("ejector_cam_and_sector",train,"drive","steel")
    pin=external(planet_teeth,second_module,12,-4.35,-3.80,C,.40,profiles.get("planet"))
    wheel=external(wheel_teeth,first_module,PHASE,-4.91,-4.37,C,.40,profiles.get("wheel"))
    hub=annulus_at(C,.40,compound_hub_radius,-4.40,-4.32)
    add(f"compound_{wheel_teeth}_{planet_teeth}",fuse(pin,hub,wheel),"compound","steel")
    angle=PHASE+180+180/motor_teeth
    add(f"motor_pinion_{motor_teeth}",external(motor_teeth,first_module,angle,-4.91,-4.37,M,.40,profiles.get("motor")),"pinion","steel")
    # Fixed intermediate journal and axial-retaining head.
    add("compound_journal",fuse(disk(.39,-6.72,-3.72,C),disk(.58,-3.74,-3.58,C)),"fixed","steel")
    front=-5.91
    shell=disk(1.70,front-12.60,front,M)
    nose=disk(.75,front-.01,front+.85,M)
    add("motor_0308_03B_envelope",fuse(shell,nose),"fixed","purchased")
    add("motor_output_shaft",disk(.40,front+.85,-3.84,M),"pinion","steel")
    # Two rigid attachment lands on the unused side of the backing plate.
    pads=[np.array(xy(5.0,i)) for i in (145,168)]
    bracket=fuse(plate_link(C,M,.75,-6.50,-5.45),plate_link(M,pads[0],.59,-6.50,-5.65),
        plate_link(pads[0],pads[1],.59,-6.50,-5.65))
    for p in pads:bracket=fuse(bracket,disk(.52,-6.10,-2.06,p))
    bracket=fuse(bracket,annulus_at(M,1.735,2.03,front-3.0,front+.02),disk(1.90,front,-5.25,M))
    bracket=sub(bracket,disk(.78,front-.01,-5.00,M),disk(.41,-6.55,-5.43,C))
    # The outboard bearing takes the gear reaction on the free side of the pinion.
    outer_post=M+np.array(xy(1.43,PHASE))
    bracket=fuse(bracket,disk(.33,-5.40,-3.86,outer_post),plate_link(outer_post,M,.47,-4.32,-3.86),
                 disk(.74,-4.32,-3.86,M))
    bracket=sub(bracket,disk(.635,-4.36,-3.82,M))
    add("pinion_support_bush",annulus_at(M,.416,.633,-4.32,-3.86),"fixed","bronze")
    # Behind the gear, a mounted cantilever rides two spherical detent seats.
    anchor=np.array(xy(5.94,96))
    bracket=fuse(bracket,plate_link(pads[0],anchor,.43,-6.5,-6.0),disk(.35,-6.1,-4.76,anchor))
    for loaded in (False,True):
        add("detent_leaf_"+("flex" if loaded else "seated"),detent_leaf(loaded,.090),
            "detent_flex" if loaded else "detent_rest","spring_steel")
    # The radial thrust shoe bears directly below the ejector instead of bending the spoke.
    stay=plate_link(S,pads[0],.43,-6.48,-5.73)
    bracket=fuse(bracket,stay,disk(.42,-6.00,-4.51,S))
    add("local_thrust_pad",disk(.33,-4.51,-4.352,S),"fixed","bronze")
    bracket=sub(bracket,disk(1.735,front-12.7,front,M))
    bracket=sub(bracket,disk(.554,-4.83,-4.505))
    add("motor_carrier",bracket,"fixed","al7075")
    # Cam follower has a narrow wear tip and a shoulder supporting the return spring.
    h=travel(45)
    stem=fuse(disk(.315,-3.0,-.04,S),disk(.3675,-2.97,-.095,S))
    flange=disk(.55,-3.11,-2.98,S)
    rx,ry=xy(1,60)
    def radial_cyl(t0,t1,z,r):
        return cylinder((S[0]+t0*rx,S[1]+t0*ry,z),(rx,ry,0),r,t1-t0)
    roller_z=-3.475
    def ear(sign):
        span=np.array(xy(1,60))*sign
        tangent=np.array([-ry,rx]);pts=[S+v*span+y*tangent for v,y in ((.29,-.12),(.41,-.12),(.41,.12),(.29,.12))]
        cheek=prism(pts,roller_z-.13,-3.04)
        return sub(cheek,radial_cyl(-.46,.46,roller_z,.111))
    add("release_plunger",fuse(flange,stem,ear(-1),ear(1)),"pusher","steel")
    add("release_roller",sub(radial_cyl(-.275,.275,roller_z,.325),radial_cyl(-.28,.28,roller_z,.114)),"pusher","steel")
    add("release_axle",radial_cyl(-.41,.41,roller_z,.110),"pusher","steel")
    add("return_spring_rest",spring_wire(*S,-2.93,-2.11),"spring_rest","spring_steel")
    add("return_spring_ejected",spring_wire(*S,-2.93+h,-2.11),"spring_out","spring_steel")

def main():
    generate()
    target=HERE/'Parts';target.mkdir(exist_ok=True)
    rows=[]
    for n,(s,group,mat) in parts.items():
        e=TopExp_Explorer(s,TopAbs_SOLID)
        if not e.More():raise ValueError(n+" empty")
        body=e.Current();e.Next()
        if e.More() or not BRepCheck_Analyzer(body).IsValid():raise ValueError(n+" not one valid solid")
        q=moved(body,dz=FACE);v,c=metrics(q)
        write_step(target/(n+'.step'),[q]);rows.append([n,group,mat,v,*c])
    with (HERE/'drive.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['part','group','material_basis','volume_mm3','com_x_mm','com_y_mm','com_z_pitch_mm']);w.writerows(rows)
def leaf_variant(output,thickness):
    if output.resolve()==HERE or not .08<=thickness<=.10:
        raise ValueError("Choose a separate drive folder and a thickness between .08 and .10 mm")
    target=output/"Parts"
    target.mkdir(exist_ok=True,parents=True)
    with (HERE/"drive.csv").open() as file:
        rows=list(csv.DictReader(file))
    for row in rows:
        name=row["part"]
        path=target/(name+".step")
        if row["group"] not in ("detent_rest","detent_flex"):
            shutil.copyfile(HERE/"Parts"/path.name,path)
            continue
        shape=moved(detent_leaf(row["group"]=="detent_flex",thickness),dz=FACE)
        solids=TopExp_Explorer(shape,TopAbs_SOLID)
        body=solids.Current()
        solids.Next()
        if solids.More() or not BRepCheck_Analyzer(body).IsValid():
            raise ValueError("Invalid detent leaf")
        volume,center=metrics(body)
        row.update(volume_mm3=volume,com_x_mm=center[0],com_y_mm=center[1],com_z_pitch_mm=center[2])
        write_step(path,[body])
    with (output/"drive.csv").open("w",newline="") as file:
        writer=csv.DictWriter(file,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--leaf-output",type=Path)
    parser.add_argument("--leaf-thickness",type=float)
    args=parser.parse_args()
    if (args.leaf_output is None)!=(args.leaf_thickness is None):
        parser.error("Supply both --leaf-output and --leaf-thickness")
    if args.leaf_output:
        leaf_variant(args.leaf_output,args.leaf_thickness)
    else:
        main()






