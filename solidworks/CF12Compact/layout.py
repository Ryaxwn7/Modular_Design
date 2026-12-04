"""Parametric first-article layout in mm. Flat profiles become native SW boss features."""
import csv
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DOCK = HERE.parent / "MagneticDock"
ID = np.eye(3)
PITCH = np.array([[1,0,0],[0,0,1],[0,-1,0]])
XOUT = np.array([[0,0,1],[1,0,0],[0,1,0]])
CAM = "../MagneticDock/Iterations/RT28AU/RT28AU_Common_Head.SLDASM"
STATES = {"Neutral":(0,0),"Pitch_P100":(0,100),"Pitch_M100":(0,-100),
          "Yaw90_P100":(90,100),"Yaw270_M100":(270,-100),"Battery_out":(0,0)}
OPTIONS = {"A":(64,44), "B":(68,24)}
PHASES={"A":(15,30,210,210), "B":(30,120,315,60)}
FRAME = ".34 .42 .49"
METAL = ".7 .73 .77"
BRASS = ".78 .56 .23"
BOARD = ".08 .47 .34"
WIRE = ".76 .24 .08"
BLACK = ".19 .2 .22"
root = ET.Element("layout",servo="../../swarm-bots/runs/mechanical_design_300g/vendor_inputs/cf12.step")


def fmt(values):
    return " ".join(f"{v:.14g}" for v in np.ravel(values))


def rz(deg):
    a=math.radians(deg)
    return np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]])


def ry(deg):
    return PITCH @ rz(deg) @ PITCH.T


def plane(n):
    z=np.array(n)/np.linalg.norm(n)
    x=np.cross([1,0,0],z)
    x/=np.linalg.norm(x)
    return np.column_stack((x,np.cross(z,x),z))


FRAMES = [plane(n) for n in [(1,1,1),(1,-1,-1),(-1,1,-1),(-1,-1,1)]]


def rectangle(x,y,w,h):
    return ("polygon",[x-w/2,y-h/2,x+w/2,y-h/2,x+w/2,y+h/2,x-w/2,y+h/2])


def circle(r,x=0,y=0):
    return ("circle",[x,y,r])


def part(name,depth,loops,color=FRAME,more=()):
    node=ET.SubElement(root,"part",name="CC_"+name,color=color)
    for label,z,h,lines in [("Base_profile",0,depth,loops),*more]:
        sk=ET.SubElement(node,"profile",label=label,start=str(z),depth=str(h))
        for kind,points in lines:
            ET.SubElement(sk,kind).text=fmt(points)


def box(name,w,h,d,color=FRAME):
    part(name,d,[rectangle(0,0,w,h)],color)


def ring(name,outer,inner,h,color=METAL):
    part(name,h,[circle(outer/2),circle(inner/2)],color)


def sector(name,inner,outer,start,finish,depth):
    angles=np.deg2rad(np.linspace(start,finish,max(3,int((finish-start)/3)+1)))
    points=[(r*math.cos(a),r*math.sin(a)) for r,aa in [(outer,angles),(inner,angles[::-1])] for a in aa]
    part(name,depth,[("polygon",np.ravel(points))],BRASS)


def assembly(name,cfgs=("Neutral",)):
    return ET.SubElement(root,"assembly",name="CC_"+name,cfg=" ".join(cfgs))


def pose(R,t):
    return fmt([*R.T.ravel(),*(np.asarray(t)/1000),1,0,0,0])


def use(group,name,t=(0,0,0),R=ID,label=None,alt=None,ref=None):
    if "/" in name: src=name
    elif name.endswith(".SLDASM"): src="CC_"+name
    else: src="Parts/CC_"+name+".SLDPRT"
    item=ET.SubElement(group,"use",src=src,id=label or name.replace(".SLDASM",""),pose=pose(R,t))
    if ref: item.set("refcfg",ref)
    for cfg,(a,b) in (alt or {}).items():
        ET.SubElement(item,"at",cfg=cfg).text=pose(a,b)


def catalog():
    box("Tattu650_max",62,33,14,".24 .33 .67")
    box("XT30_mated_reserve",16,10,8,BRASS)
    box("Balance_3P_reserve",10,9,5,WIRE)
    box("PCB",48,29,1.6,BOARD)
    box("ESP32_WROOM_envelope",18,25.5,3.2,METAL)
    box("Regulator_and_sense_zone",12,12,5,BLACK)
    box("VBAT_switch_and_shunt",10,8,3,BRASS)
    box("Bus_branch_header",6,5,5,BLACK)
    box("Antenna_clearance",18,6,5,".58 .74 .81")
    # The drawer is extruded along X. The rectangular cutout is an actual through channel.
    part("Drawer",65,[rectangle(0,0,38,19),rectangle(0,0,35,16)])
    box("End_cover",38,19,1.5)
    box("PCB_rail",48,2,2)
    box("AMP_3P_bend_reserve",8,12,6,WIRE)
    ring("Radial_6800",19,10,5)
    ring("Bearing_seat",23,19,11,FRAME)
    ring("Spindle_A",10,4,16.4)
    ring("Spindle_B",10,6,24)
    ring("Yaw_hub",19,10,3,BRASS)
    ring("Through_ring_LPT009",35,9.55,26.6,BLACK)
    ring("Shaft_collar_9p55",9.55,4,26.6)
    box("Anti_rotation_tab",8,2,12)
    part("LPC06A_capsule",19.2,[circle(11)],BLACK)
    flange=[circle(22.25),circle(11)]+[circle(2.6,17.45*math.cos(i*math.tau/3),17.45*math.sin(i*math.tau/3)) for i in range(3)]
    part("LPC06A_flange",2.4,flange,METAL)
    part("LPC06A_rotor",9.2,[circle(3.9)],BLACK)
    trimmed=("polygon",[-6.5,-25.5,6.5,-25.5,10,-23.5,12.5,-19,12.5,10.5,-12.5,10.5,-12.5,-19,-10,-23.5])
    part("CF_mount",2,[trimmed,circle(8.6)]+[circle(.85,x,y) for x in (-8,8) for y in (-22.5,7.5)])
    horn=[circle(8),circle(2.85)]+[circle(.85,x,y) for x in (-6/np.sqrt(2),6/np.sqrt(2)) for y in (-6/np.sqrt(2),6/np.sqrt(2))]
    for key,depth in [("Pitch_horn_adapter",3.7),("A_horn_adapter",1.8),("B_horn_adapter",1.2)]:
        part(key,depth,horn,BRASS)
    sector("Pitch_stop_fixed",5.5,9,23,157,.75)
    sector("Pitch_stop_dog",5.8,8.7,-94,-86,.75)
    for variant,offset,span in [("A",0,29),("B",32,8)]:
        bores=[]
        for x in (-8,8):
            for y in (-22.5,7.5):
                if variant=="A":bores.append(circle(.85,x,y))
                else:
                    slot=[(x+.85*math.cos(a),y+dy+.85*math.sin(a)) for dy,start in [(1,0),(-1,math.pi)]
                          for a in np.linspace(start,start+math.pi,13)]
                    bores.append(("polygon",np.ravel(slot)))
        part(variant+"_motor_flange",2,[rectangle(0,-7.5,42,36),circle(8.6 if variant=="A" else 9.2)]+bores)
        part(variant+"_bearing_bridge",1.4,[rectangle(0,-offset/2-2,42,offset+24),circle(7.8)])
        box(variant+"_bridge_column",3,4,span+.4)
    ring("Yaw_pulley_20T",12.22,4.95,5.5,BRASS)
    ring("Driven_pulley_20T",12.22,10,6,BRASS)
    def belt_loop(radius):
        points=[(radius*math.cos(a),dy+radius*math.sin(a)) for dy,start in [(0,0),(-32,math.pi)]
                for a in np.linspace(start,start+math.pi,25)]
        return ("polygon",np.ravel(points))
    part("Timing_belt",5,[belt_loop(7.52),belt_loop(6.14)],BLACK)
    part("Belt_guard",.5,[rectangle(0,-13,25,55),circle(11.7),circle(3.3,0,-32)])
    box("Guard_post",2,2,8.8)
    cheek=[rectangle(0,-12.5,12,39),circle(2.5),circle(1.1,0,-29)]
    part("Fork_cheek",2,cheek)
    part("Driven_cheek",2,cheek+horn[2:])
    part("Fork_bridge",4,[rectangle(0,-2,12,40),rectangle(-2,-3.25,4.15,4.15)])
    part("Tube_socket",4.8,[rectangle(-2,-3.25,7,7),rectangle(-2,-3.25,4.15,4.15)])
    part("Tube_extension",7.05,[rectangle(-2,-3.25,4,4),rectangle(-2,-3.25,3,3)],BLACK)
    ring("Pitch_support_bearing",10,5,4)
    part("Pitch_axle",7,[circle(2.5)],METAL)
    part("Shoulder_web",4,[rectangle(0,3,13,18),circle(5)],FRAME)
    part("Carrier_base",3,[rectangle(0,-2.5,20,37),circle(5.1)])
    box("Pitch_mount_riser",16,2,1.5)
    box("Fixed_wire_exit",5,6,8,WIRE)
    box("Rotating_wire_exit",4,5,7,WIRE)
    box("Shoulder_anchor",4,12,18)
    part("M1p6_screw_reserve",1.6,[circle(1.4)],METAL)


def central():
    group=assembly("Electronics")
    use(group,"PCB",t=(0,0,11.5))
    use(group,"ESP32_WROOM_envelope",t=(-14,-1,13.1))
    use(group,"Antenna_clearance",t=(-14,11,16.3))
    use(group,"Regulator_and_sense_zone",t=(4,-6.5,13.1))
    use(group,"VBAT_switch_and_shunt",t=(17.5,-6,13.1))
    for i in range(4):
        use(group,"Bus_branch_header",t=(i*7,10,13.1),label=f"Branch_{i+1}")
    for side in (-1,1):
        use(group,"PCB_rail",t=(0,side*13,9.5),label=f"Rail_{side+2}")
    group=assembly("Battery_cassette")
    use(group,"Tattu650_max",t=(0,0,-7))
    use(group,"XT30_mated_reserve",t=(40,6,-4))
    use(group,"Balance_3P_reserve",t=(37,-7,-2.5))


def drive(variant):
    group=assembly(variant+"_fixed")
    direct=variant=="A"
    y=0 if direct else -32
    use(group,"CF12_6",t=(0,y,-7.3),label="Yaw_CF12")
    use(group,variant+"_motor_flange",t=(0,y,-3.8))
    for i,(x,dy) in enumerate((x,dy) for x in (-8,8) for dy in (-22.5,7.5)):
        use(group,"M1p6_screw_reserve",t=(x,y+dy,-1.8),label=f"Mount_screw_{i+1}")
    use(group,"AMP_3P_bend_reserve",t=(0,y-31,-22),label="Yaw_plug")
    use(group,"Shoulder_anchor",t=(18,y-8,-21.8))
    z=29 if direct else 8
    use(group,"Bearing_seat",t=(0,0,z))
    use(group,variant+"_bearing_bridge",t=(0,0,z-1.4))
    for i in (-1,1):
        use(group,variant+"_bridge_column",t=(19.5*i,y-8,-1.8),label=f"Bridge_column_{i+2}")
    for i in range(2): use(group,"Radial_6800",t=(0,0,z+i*6),label=f"Yaw_bearing_{i+1}")
    if direct:
        use(group,"Through_ring_LPT009",t=(0,0,1))
        use(group,"Anti_rotation_tab",t=(0,18.5,8))
        use(group,"Fixed_wire_exit",t=(0,-20.6,5))
    else:
        use(group,"LPC06A_capsule",t=(0,0,-30))
        use(group,"LPC06A_flange",t=(0,0,-24.9))
        use(group,"LPC06A_rotor",t=(0,0,-10.8))
        use(group,"Fixed_wire_exit",t=(0,0,-38))
        use(group,"Belt_guard",t=(0,0,6.1))
        for i in (-1,1):
            use(group,"Guard_post",t=(i*10.5,-16,-2.7),label=f"Guard_post_{i+2}")
        use(group,"Timing_belt",t=(0,0,.4))
        use(group,"Yaw_pulley_20T",t=(0,-32,.4))
        use(group,"B_horn_adapter",t=(0,-32,-.8))
        use(group,"Driven_pulley_20T")


def moving(variant):
    direct=variant=="A"
    group=assembly(variant+"_carrier")
    # Origin at Pitch pivot. Outboard bearing cartridge ends at pivot minus 16 mm.
    pivot=OPTIONS[variant][1]+17
    use(group,"CF12_6",t=(0,7.8,0),R=PITCH,label="Pitch_CF12")
    use(group,"CF_mount",t=(0,11.3,0),R=PITCH,label="Pitch_mount")
    use(group,"AMP_3P_bend_reserve",t=(14.2,0,5),label="Pitch_plug")
    use(group,"Carrier_base",t=(0,0,-15))
    use(group,"Shoulder_web",t=(0,-21,0),R=PITCH)
    use(group,"Pitch_support_bearing",t=(0,-21,0),R=PITCH)
    use(group,"Pitch_stop_fixed",t=(0,-21.75,0),R=PITCH)
    use(group,"Pitch_mount_riser",t=(0,12.3,-12))
    use(group,"Yaw_hub",t=(0,0,-18))
    if direct:
        use(group,"A_horn_adapter",t=(0,0,-.8-pivot))
        use(group,"Shaft_collar_9p55",t=(0,0,1-pivot))
        use(group,"Spindle_A",t=(0,0,27.6-pivot))
    else:
        use(group,"Spindle_B",t=(0,0,-pivot))
    use(group,"Rotating_wire_exit",t=(14.5,5,-22))


def distal():
    group=assembly("Distal")
    for i,y in enumerate((-24,18)):
        use(group,"Driven_cheek" if y>0 else "Fork_cheek",t=(0,y,0),R=PITCH,label=f"Fork_side_{i+1}")
    use(group,"Pitch_horn_adapter",t=(0,14.3,0),R=PITCH)
    use(group,"Pitch_stop_dog",t=(0,-22,0),R=PITCH)
    use(group,"Pitch_axle",t=(0,-24,0),R=PITCH)
    use(group,"Fork_bridge",t=(0,0,29))
    use(group,"Tube_socket",t=(0,0,33))
    use(group,"Tube_extension",t=(0,0,29))
    use(group,"../MagneticDock/Parts/MD_lower_tube.SLDPRT",label="Carbon_square_tube")
    use(group,CAM,label="RT28AU_foot",ref="Captured")
    for r in csv.DictReader((DOCK/"Electronics/electronics.csv").open()):
        name=r["part"]
        use(group,"../MagneticDock/Parts/MD_"+name+".SLDPRT",label=name)


def tops():
    for variant,(r,h) in OPTIONS.items():
        group=assembly(variant+"_Layout",STATES)
        use(group,"Drawer",t=(-32.5,0,0),R=XOUT)
        use(group,"Electronics.SLDASM")
        use(group,"Battery_cassette.SLDASM",alt={"Battery_out":(ID,[90,0,0])})
        use(group,"End_cover",t=(49,0,0),R=XOUT,alt={"Battery_out":(XOUT,[50,45,0])})
        for leg,R in enumerate(FRAMES):
            t=R[:,2]*r
            seat=R@rz(PHASES[variant][leg])
            use(group,variant+"_fixed.SLDASM",t=t,R=seat,label=f"Shoulder_{leg+1}")
            offset=0 if variant=="A" else -32
            end=t+seat@[18,offset-8,-21.8]
            # Braces terminate flush on the solid shell wall and the inboard anchor face.
            # Keep the top rail clear of the board by landing on the drawer end strip.
            if abs(end[1])-19 > abs(end[2])-9.5 or abs(end[1])>23:
                normal=np.array([0,np.sign(end[1]),0])
                start=np.array([np.clip(end[0],-26,26),normal[1]*19,np.clip(end[2],-4,4)])
            else:
                normal=np.array([0,0,np.sign(end[2])])
                start=np.array([np.copysign(29,end[0]),np.clip(end[1],-12,12),normal[2]*9.5])
            if leg==0:start[1]=6
            a=seat[:,0]-normal*(normal@seat[:,0])
            a/=np.linalg.norm(a)
            b=np.cross(normal,a)
            brace=variant+f"_brace_{leg+1}"
            node=ET.SubElement(root,"part",name="CC_"+brace,color=FRAME)
            stations=[(start,a*1.9,b*3.5)]
            if normal[2]>0:
                stations.append((start+normal*12,a*1.9,b*3.5))
            if leg==0:
                waypoint=(stations[-1][0]+end)/2
                stations.append((waypoint,seat[:,0]*1.9,seat[:,1]*3.5))
            if (variant,leg)==("B",3):
                stations.append((end-seat[:,2]*9,seat[:,0]*1.9,seat[:,1]*3.5))
            stations.append((end,seat[:,0]*1.9,seat[:,1]*3.5))
            for center,x,y in stations:
                ET.SubElement(node,"section").text=fmt([center+i*x+j*y for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]])
            use(group,brace)
        pivot=FRAMES[0][:,2]*(r+h+17)
        for name in ("carrier","Distal"):
            states={}
            for cfg,(y,p) in STATES.items():
                rot=FRAMES[0]@rz(y)
                if name=="Distal": rot=rot@ry(p)
                states[cfg]=(rot,pivot)
            src=variant+"_carrier.SLDASM" if name=="carrier" else "Distal.SLDASM"
            use(group,src,t=pivot,R=FRAMES[0],label=name,alt=states)


if __name__ == "__main__":
    catalog()
    central()
    for variant in OPTIONS:
        drive(variant)
        moving(variant)
    distal()
    tops()
    ET.indent(root)
    ET.ElementTree(root).write(HERE/"layout.xml",encoding="utf-8",xml_declaration=True)
