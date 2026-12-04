"""Solve the opposing tension flanges and moving compression jaws on all three sites together."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.sparse import hstack
from skfem import Basis,ElementTetP2,ElementVector
from skfem.models.elasticity import linear_elasticity

import mating_contact as mate
import receiver_lip_fem as passive
from rotor_contact import rotor_mesh
from vertex_stress import peak


def elastic(basis,E,nu):
    return linear_elasticity(E*nu/((1+nu)*(1-2*nu)),E/(2*(1+nu))).assemble(basis).tocsc()


def rotor_pose(mesh,basis,displacement):
    reference=mesh.p.T-np.array([0.,0.,mate.FACE])
    moved=reference+displacement[basis.nodal_dofs].T
    hub=(np.linalg.norm(reference[:,:2],axis=1)<3.9)&(reference[:,2]<-1.35)
    if np.count_nonzero(hub)<18:
        raise ValueError("Insufficient hub vertices to reconstruct the rotor pose")
    p,q=reference[hub],moved[hub]
    u,_,vt=np.linalg.svd((p-p.mean(axis=0)).T@(q-q.mean(axis=0)))
    vt[-1]*=np.linalg.det(vt.T@u.T)
    rotation=vt.T@u.T
    translation=q.mean(axis=0)-rotation@p.mean(axis=0)
    error=np.linalg.norm(moved-reference@rotation.T-translation,axis=1)
    faces=mesh.boundary_facets()
    edges=np.unique(mesh.f2e[:,faces])
    nodes=np.unique(mesh.facets[:,faces])
    node_error=moved-reference@rotation.T-translation
    ends=mesh.edges[:,edges]
    mid=reference[ends].mean(axis=0)
    mid_error=mid+displacement[basis.edge_dofs[:,edges]].T-mid@rotation.T-translation
    # The P2 triangle is inside the convex hull of its three vertex and three
    # edge Bernstein controls. This also bounds points between mesh vertices.
    controls=2.*mid_error-.5*node_error[ends].sum(axis=0)
    bound=max(error[nodes].max(),np.linalg.norm(controls,axis=1).max())
    return dict(rotation=rotation.tolist(),translation_mm=translation.tolist(),reference_lift_mm=.70,
                hub_vertices=int(sum(hub)),worst_hub_residual_mm=error[hub].max(),
                worst_rotor_vertex_residual_mm=error.max(),rotor_surface_residual_bound_mm=bound)


def write_rotor_surface(path,mesh,basis,u):
    """P2 boundary triangles as exact quadratic Bernstein control nets in the pre-lift frame."""
    faces=mesh.boundary_facets()
    triangles=mesh.facets[:,faces].T
    points=mesh.p.T-[0.,0.,mate.FACE]
    deformed=points+u[basis.nodal_dofs].T
    edge_nodes=mesh.edges.T
    midpoint=points[edge_nodes].mean(axis=1)+u[basis.edge_dofs].T
    controls=2.*midpoint-.5*deformed[edge_nodes].sum(axis=1)
    edges=mesh.f2e[:,faces].T
    ordered=[]
    for a,b in ((0,1),(1,2),(2,0)):
        target=np.sort(triangles[:,[a,b]],axis=1)
        mask=np.all(edge_nodes[edges]==target[:,None,:],axis=2)
        if not np.all(mask.sum(axis=1)==1):
            raise ValueError("Cannot identify quadratic boundary edges")
        ordered.append(edges[mask])
    net=np.concatenate((deformed[triangles],controls[np.column_stack(ordered)]),axis=1)
    np.savez_compressed(path,controls=net)


def surface_errors(rows,nominal):
    sites=(0.,120.,240.)
    tension=np.array([row["sign"]>0 for row in rows])
    site=np.array([row["site_deg"] for row in rows])
    critical=max(sites,key=lambda s:nominal[(site==s)&tension].sum())
    mask=tension&(site==critical)
    xy=np.array([[row["x_mm"],row["y_mm"]] for row in rows])[mask]@mate.rotation(26.+critical)
    radius=np.linalg.norm(xy,axis=1)
    arc=np.arctan2(xy[:,1],xy[:,0])*5.66
    bow=np.cos(np.pi*(arc-arc.mean())/np.ptp(arc))
    slope=np.tan(np.deg2rad(.20))
    shapes=[("tangent_plus",slope*xy[:,1]),("tangent_minus",-slope*xy[:,1]),
            ("radial_plus",slope*(radius-5.)),("radial_minus",-slope*(radius-5.))]
    for sign in (1,-1):
        suffix="plus" if sign==1 else "minus"
        shapes.extend([("crown_"+suffix,sign*slope*xy[:,1]-.009*bow),
                       ("hollow_"+suffix,sign*slope*xy[:,1]+.009*bow)])
    for name,values in shapes:
        delta=np.zeros(len(rows))
        delta[mask]=values
        yield name,critical,delta


def face_columns(a,b,cfg,clock,offset,radial_cells,arc_cells):
    cols_a=[];cols_b=[];rows=[]
    turn=26.
    M=mate.rotation(clock-turn)@np.diag([1.,-1.])
    # Offset is the peer axis in the active stationary foot frame.
    shift=-np.diag([1.,-1.])@mate.rotation(-clock)@np.asarray(offset)
    jaw=cfg["compression_jaw"]
    inner=cfg["inner_bearing"]
    lowest=4.12-inner.get("inward_extension_mm",0.)
    jaw_band=(lowest-.08,4.55) if jaw["side"]=="inner" else (5.38,5.965)
    for site in (0.,120.,240.):
        R=mate.rotation(site)
        for compression in (False,True):
            sign=-1. if compression else 1.
            za=jaw["limit_face_z_mm"] if compression else mate.FACE-.335+cfg["hook_advance_mm"]
            zb=mate.FACE if compression else mate.FACE-cfg["lip_thickness_mm"]
            fa=mate.pressure_facets(a.mesh,a,za,R,np.zeros(2),formed=True,min_x=lowest-.21,upward=compression)
            fb=mate.pressure_facets(b.mesh,b,zb,M@R,shift,formed=True,min_x=lowest-.21,upward=compression,
                                    inner_floor=None if compression else inner["receiver_floor_mm"])
            bands=[("compression_jaw",jaw_band)] if compression else [
                ("outer_tension",(5.46,5.90)),("inner_tension",(lowest,4.47))]
            for name,band in bands:
                polys,_,_=mate.pressure_grid(fa,fb,radial_cells,arc_cells,band)
                wa=mate.cell_weights(fa,polys,a.N)
                wb=mate.cell_weights(fb,polys,b.N)
                center=np.array([poly.centroid.coords[0] for poly in polys])
                world=center@mate.rotation(turn+site).T
                # Both mesh frames use z increasing toward their respective mating faces.
                height_a=wa.T@(a.doflocs[2]-mate.FACE)
                height_b=wb.T@(b.doflocs[2]-mate.FACE)
                gap=sign*(height_a+height_b+.70)
                # Check resultant location as well as the scalar force of each patch.
                local_xy=np.column_stack((wa.T@a.doflocs[0],wa.T@a.doflocs[1]))
                if np.max(abs(local_xy-center@R.T))>1e-5:
                    raise ValueError("Integrated force application points lost the polygon moments")
                for i,poly in enumerate(polys):
                    rows.append(dict(site_deg=site,land=name,sign=sign,x_mm=world[i,0],y_mm=world[i,1],
                                     area_mm2=poly.area,reference_gap_mm=gap[i]))
                cols_a.append(wa*sign)
                cols_b.append(wb*sign)
    return hstack(cols_a,format="csc"),hstack(cols_b,format="csc"),rows


def run(args):
    folder=args.candidate
    load_folder=args.comparison_load or folder
    witness=load_folder/"Proof/Loads/rim_reactions.json"
    load_data=json.loads(witness.read_bytes())
    case=load_data["worst_selected_hook" if args.witness=="tension" else "worst_compression_jaw_witness"]
    config=folder/"model.json"
    cfg=json.loads(config.read_bytes())
    root=Path(__file__).resolve().parent
    hook=(root/cfg["rotor"]).parent/"mesh_limit.step"
    cap=root/cfg["cap"]
    back=root/cfg["back"]
    material=root/"rotor_alloy_comparison.json"
    alloy=json.loads(material.read_bytes())
    welds=[next(back.parent.glob("*rim_laser_weld.step")),*sorted(back.parent.glob("*hub_plug_weld_*.step"))]
    sources=[config,hook,cap,back,*welds,witness,material,Path(__file__),root/"joint_equilibrium.py",
             root/"mating_contact.py",root/"receiver_lip_fem.py",root/"rotor_contact.py",root/"distributed_stops.py",
             root/"vertex_stress.py",root/"back_body_fem.py"]
    guide_file=load_folder/"Proof/Loads/guide_engagement.json"
    if args.own_guides:
        if not (args.elastic_seats and args.guide_path):
            raise ValueError("Active guide reactions require elastic thrust seats and a guide sharing case")
        sources.append(root/"own_guide_reactions.py")
    if args.elastic_seats:
        args.own_seats=True
    if args.guide_path:
        sources.extend([guide_file,root/"guide_bearing_load.py",root/"hook_wrenches.py"])
    if args.front_sectors:
        sources.append(root/"joint_front_faces.py")
    if args.own_seats:
        if not args.front_sectors:
            raise ValueError("Own housing recovery requires the opposing front-face solution")
        sources.append(root/"thrust_seat_transfer.py")
    def hashes():
        return {str(p.resolve().relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    stamp=hashes()
    passive.STEP=cap;passive.BACK=back;passive.WELD_FILES=welds
    passive.OUTER_ONLY=passive.NEAR_RIM_BAND=passive.INNER_LAND=passive.REFINE_PEER_LANDS=True
    passive.RIM_IN,passive.RIM_OUT=cfg["weld_radii_mm"]
    passive.INNER_EXTENSION=cfg["inner_bearing"].get("inward_extension_mm",0.)
    passive.LIP_THICKNESS=cfg["lip_thickness_mm"]
    passive.OUTER_EDGE=cfg["receiver_edge_max_mm"]
    passive.LIP_MESH=args.face_mesh;passive.RIM_MESH=.10
    mesh_b,ncap=passive.grid(args.mesh,0.,split_flat=False,joint_lands=True)
    mesh_a=rotor_mesh(hook,args.mesh,0.,5.67,.06,2.05,3.5,.085,args.face_mesh,split_flat=False,
                      advance=cfg["hook_advance_mm"],inner_land=True,inner_extension=passive.INNER_EXTENSION,
                      joint_lands=True)
    elem=ElementVector(ElementTetP2())
    ab=Basis(mesh_a,elem,intorder=2);pb=Basis(mesh_b,elem,intorder=2)
    P,Q,rows=face_columns(ab,pb,cfg,case["clock_deg"],args.offset,args.radial_cells,args.arc_cells)
    n_hook=P.shape[1]
    own_front=None
    if args.front_sectors:
        from joint_front_faces import front_columns
        own_front,peer_front,front_rows=front_columns(pb,case["clock_deg"],args.offset,args.front_sectors)
        Q=hstack((Q,peer_front),format="csc")
        rows.extend(front_rows)
    print(f"{len(rows)} paired cells, {n_hook} on moving hooks; {mesh_a.nelements}/{mesh_b.nelements} tetrahedra",flush=True)
    Kb=elastic(pb,114000.,.34)
    lid=pb.with_elements(np.arange(ncap))
    Kb+=elastic(lid,109600.,.32)-elastic(lid,114000.,.34)
    applied=np.array([float(case[k]) for k in ("Fx_N","Fy_N","Fz_N","Mx_Nmm","My_Nmm","Mz_Nmm")])
    guide_wrench=np.zeros(6)
    guide_rows=[]
    guide_displacement=0.
    guide_gap=0.
    own_guide_column=None
    own_guide_rows=[]
    seat_offset=0.
    columns=[Q]
    if own_front is not None:
        columns.append(own_front)
    if args.guide_path:
        from guide_bearing_load import guide_system
        if np.linalg.norm(args.offset)>0.:
            raise ValueError("The dowel surface model currently requires concentric axes")
        guide_data=json.loads(guide_file.read_bytes())
        force_column,guide_wrench,guide_rows=guide_system(pb,guide_data["full_diameter_geometry"],
            case["clock_deg"],load_data["measured_seat_gap_mm"],load_data["loaded_lift_mm"],
            applied[:3],applied[3:],None if args.guide_path=="shared" else int(args.guide_path))
        columns.append(force_column)
        if args.own_guides:
            from own_guide_reactions import own_guides
            own_guide_column,own_guide_rows=own_guides(pb,guide_data["full_diameter_geometry"],case["clock_deg"],
                load_data["measured_seat_gap_mm"],load_data["loaded_lift_mm"],guide_rows,args.guide_band_fraction)
            columns.append(own_guide_column)
    solution=mate.passive_compliance(mesh_b,pb,Kb,hstack(columns,format="csc"),0.,return_solver=args.elastic_seats)
    combined,U=solution[:2]
    n=len(rows)
    Cp=combined[:n,:n].copy()
    Up=U[:,:n]
    if own_front is not None:
        end=n+own_front.shape[1]
        # The active receiver is a second elastic body, independent of the
        # opposed receiver. Only its own front pressure columns act upon it.
        Cp[n_hook:,n_hook:]+=combined[n:end,n:end]
        own_fields=U[:,n:end]
    if args.guide_path:
        peer_col=-2 if args.own_guides else -1
        guide_gap=combined[:n,peer_col].copy()
        guide_displacement=U[:,peer_col]
        if args.own_guides:
            guide_gap[n_hook:]+=combined[n:end,-1]
    if not args.own_seats:
        del Kb
    coupling=None
    if args.own_seats:
        from thrust_seat_transfer import seat_columns,apply_transfer,housing_blocks
        support_map=seat_columns(mesh_a,ab,mesh_b,pb,cap,back,with_geometry=True)
        if args.elastic_seats:
            coupling=housing_blocks(support_map[0],own_fields,n_hook,solution[2])
            if args.own_guides:
                seat_offset=np.asarray(support_map[0].T@U[:,-1]).ravel()
    del solution
    E=alloy["E_MPa"];nu=E/(2*alloy["G_MPa"])-1
    Ka=elastic(ab,E,nu)
    C,rotor=mate.support_condensation(mesh_a,ab,cap,back,0.,Ka,P,40000.,.010,.005,distributed=True)
    del Ka
    sign=np.array([r["sign"] for r in rows])
    A=sign*np.array([np.ones(len(rows)),[r["y_mm"] for r in rows],[-r["x_mm"] for r in rows]])
    gap=np.array([r["reference_gap_mm"] for r in rows])
    wrench=(applied-guide_wrench)[2:5]
    Cp[:n_hook,:n_hook]+=C
    own_cases=[]
    def solve_state(profile,critical,delta,output):
        alpha,q,slack=rotor.joint(Cp,gap+delta+guide_gap,A,wrench,housing=coupling,seat_offset=seat_offset)
        ua,reactions=rotor(alpha[:n_hook]);ub=Up@alpha+guide_displacement
        if args.own_seats:
            load,detail=apply_transfer(*support_map[:4],reactions,pb)
            from scipy.sparse import csc_matrix
            front_load=csc_matrix((own_front@alpha[n_hook:])[:,None])
            if own_guide_column is not None:
                front_load+=own_guide_column
            movement=None if coupling is None else coupling[0].T@alpha+coupling[1]@reactions+seat_offset
            own_cases.append((profile,output,front_load+load,detail,reactions.copy(),movement))
        for i,row in enumerate(rows):
            row.update(normal_N=alpha[i],pressure_MPa=alpha[i]/row["area_mm2"],loaded_slack_mm=slack[i])
        results={}
        for label,basis,u,modulus,poisson,ids in (
                ("rotor",ab,ua,E,nu,None),("receiver",pb,ub,109600.,.32,np.arange(ncap)),
                ("back_and_weld",pb,ub,114000.,.34,np.arange(ncap,mesh_b.nelements))):
            value,element,point=peak(basis,u,modulus,poisson,ids)
            results[label]=dict(vertex_MPa=value,element=element,position_mm=point)
        if own_front is not None:
            own_u=own_fields@alpha[n_hook:]
            value,element,point=peak(pb,own_u,109600.,.32,np.arange(ncap))
            results["active_receiver_from_front_contact"]=dict(vertex_MPa=value,element=element,position_mm=point)
        if hashes()!=stamp:
            raise ValueError("A joint solve input changed during the run")
        output.mkdir(exist_ok=True,parents=True)
        with (output/"paired_cells.csv").open("w",newline="") as stream:
            writer=csv.DictWriter(stream,fieldnames=rows[0])
            writer.writeheader();writer.writerows(rows)
        # This bound covers the undeformed entire R6.50 rim at any azimuth. A
        # negative value requires a cap-to-cap contact model before qualification.
        out=dict(case=case,requested_Fz_Mx_My=wrench.tolist(),recovered_Fz_Mx_My=(A@alpha).tolist(),
                 center_opening_mm=q[0],slopes_rad=q[1:].tolist(),tilt_deg=np.rad2deg(np.arctan(np.linalg.norm(q[1:]))),
                 rotor_pose=rotor_pose(mesh_a,ab,ua),
                 undeformed_rim_gap_min_mm=q[0]-6.50*np.linalg.norm(q[1:]),peaks=results,inputs=stamp,
                 settings=vars(args),scope="Axial and bending transfer through all three moving double-sided hooks. "
                 "The shell rim, guide shear and torque are not active in this calculation. "
                 "Elastic rotor and peer receiver; own stationary seats represented by unilateral support foundations.")
        if args.guide_path:
            recovered=guide_wrench.copy()
            recovered[2:5]+=A@alpha
            if np.max(abs(recovered-applied))>3e-6:
                raise ValueError("The applied six-component wrench does not balance")
            out.update(requested_wrench=applied.tolist(),recovered_wrench=recovered.tolist(),
                       guide_wrench=guide_wrench.tolist(),guide_bores=guide_rows,
                       scope="Nominal guide contact depth and a prescribed dowel sharing pattern. "
                             "Three double-sided hooks equilibrate with the welded receiver and guide-bore tractions. "
                             "Own stationary stops are unilateral elastic foundations. Shell rim contact, "
                             "elastic impact and active plunger stresses are outside this solve.")
        if own_front is not None:
            out["stationary_front"]=dict(cells=len(rows)-n_hook,contact_area_discretized_mm2=sum(r["area_mm2"] for r in rows[n_hook:]),
                                        force_N=float(np.sum(alpha[n_hook:])),active_cells=int(np.sum(alpha[n_hook:]>1e-5)))
            out["scope"]="Elastic peer receiver, active rotor, and a second elastic stationary front face. " + (
                "The three guide bores carry the prescribed in-plane wrench. " if args.guide_path else
                "Normal force and bending only. ") + (
                "Own rotor thrust seats remain independent unilateral foundations. "
                "The own receiver front stress excludes these thrust-seat loads.")
        out["surface_form"]=dict(profile=profile,tension_site_deg=critical,local_gap_min_mm=float(delta.min()),local_gap_max_mm=float(delta.max()))
        if args.elastic_seats:
            out["scope"]="Both welded housings and the moving rotor deform under the simultaneous face and thrust reactions. Local stop compliance is superimposed on the housing deformation. In-plane wrench follows the selected guide sharing."
        out["load_source_candidate"]=load_folder.name
        if args.own_guides:
            out["active_guide_bearings"]=own_guide_rows
            out["scope"]+=" The load and couple on each active plunger are transferred to two compressive bands on its own guide bore."
        out["geometry_candidate"]=folder.name
        if args.elastic_seats:
            surface=output/"deformed_rotor_surface.npz"
            write_rotor_surface(surface,mesh_a,ab,ua)
            out["deformed_rotor_sha256"]=hashlib.sha256(surface.read_bytes()).hexdigest()
        if args.comparison_load:
            out["scope"]+=" Matched-load geometry comparison using the other candidate's external wrench, guide depth, and seating pose."
        (output/"joint_faces.json").write_text(json.dumps(out,indent=2,default=str))
        print(results,flush=True)
        return alpha,out
    nominal,baseline=solve_state("flat",None,np.zeros(len(rows)),args.output)
    if args.face_errors:
        records=[]
        def record(name,out):
            return dict(profile=name,site_deg=out["surface_form"]["tension_site_deg"],
                        rotor_MPa=out["peaks"]["rotor"]["vertex_MPa"],receiver_MPa=out["peaks"]["receiver"]["vertex_MPa"],
                        back_weld_MPa=out["peaks"]["back_and_weld"]["vertex_MPa"],tilt_deg=out["tilt_deg"],
                        opening_mm=out["center_opening_mm"],rotor_surface_residual_mm=out["rotor_pose"]["rotor_surface_residual_bound_mm"])
        records.append(record("flat",baseline))
        for name,site,delta in surface_errors(rows,nominal):
            _,out=solve_state(name,site,delta,args.output/"Form"/name)
            records.append(record(name,out))
        with (args.output/"surface_form.csv").open("w",newline="") as stream:
            writer=csv.DictWriter(stream,fieldnames=records[0])
            writer.writeheader();writer.writerows(records)
    if args.own_seats:
        del U,Up,own_fields,guide_displacement,rotor
        loads=hstack([c[2] for c in own_cases],format="csc")
        _,housing=mate.passive_compliance(mesh_b,pb,Kb,loads,0.)
        del Kb
        if hashes()!=stamp:
            raise ValueError("Housing recovery sources changed")
        for i,(profile,output,_,detail,reactions,movement) in enumerate(own_cases):
            u=housing[:,i]
            displacement=np.asarray(support_map[0].T@u).ravel()
            engaged=reactions>1e-6
            detail.update(profile=profile,min_loaded_seat_displacement_mm=displacement[engaged].min(),
                          max_loaded_seat_displacement_mm=displacement[engaged].max(),
                          scope="One-way recovery of solved rotor thrust reactions plus stationary front contact. "
                                "Own guide plunger transverse reactions and housing compliance feedback are excluded.")
            if movement is not None:
                error=float(max(abs(displacement-movement)))
                if error>2e-6:
                    raise ValueError(f"Recovered housing displacement differs from the coupled solution by {error} mm")
                detail.update(recovery_error_mm=error,scope="Own welded housing, with its front face and thrust seats solved simultaneously. Own guide plunger transverse reactions are excluded.")
                if args.own_guides:
                    detail["scope"]="Own welded housing loaded through front face, thrust seats and active plunger guide bores. Both pin reactions and their bearing couples are included."
            with (output/"engaged_thrust_seats.csv").open("w",newline="") as stream:
                writer=csv.writer(stream)
                writer.writerow(["x_mm","y_mm","stationary_z_mm","normal_sign","area_mm2","reaction_N","pressure_MPa","seat_motion_mm"])
                for j in np.flatnonzero(engaged):
                    area=support_map[5][j]
                    writer.writerow([*support_map[2][j],support_map[4][j],support_map[1][j],area,reactions[j],reactions[j]/area,displacement[j]])
            for label,modulus,poisson,ids in (("receiver",109600.,.32,np.arange(ncap)),
                    ("back_and_weld",114000.,.34,np.arange(ncap,mesh_b.nelements))):
                value,element,point=peak(pb,u,modulus,poisson,ids)
                detail[label]=dict(peak_MPa=value,element=element,point_mm=point)
            (output/"own_housing.json").write_text(json.dumps(detail,indent=2))



if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("candidate",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--comparison-load",type=Path,help="Apply this revision's recorded wrench and guide geometry for a controlled comparison")
    p.add_argument("--witness",choices=("tension","compression"),default="tension")
    p.add_argument("--mesh",type=float,default=.15);p.add_argument("--face-mesh",type=float,default=.062)
    p.add_argument("--radial-cells",type=int,default=3);p.add_argument("--arc-cells",type=int,default=7)
    p.add_argument("--offset",nargs=2,type=float,default=[0.,0.])
    p.add_argument("--face-errors",action="store_true",help="Sweep tilt and bow on the most loaded tensile hook at this wrench")
    p.add_argument("--own-seats",action="store_true",help="Recover own housing stress with mapped rotor thrust reactions")
    p.add_argument("--elastic-seats",action="store_true",help="Couple the welded housing compliance back into the thrust and front contacts")
    p.add_argument("--own-guides",action="store_true",help="Apply dowel force and couple to the active-side guide bores")
    p.add_argument("--guide-band-fraction",type=float,default=1/3,help="Fraction of engaged own bore length in each end bearing band")
    p.add_argument("--guide-path",choices=("shared","0","1","2"))
    p.add_argument("--front-sectors",type=int,default=0,help="Azimuthal sectors across both stationary receiver faces")
    run(p.parse_args())
