"""Transfer the opposed dowel bearing force and couple into each active-side guide bore."""
import numpy as np
from scipy.sparse import csc_matrix

from guide_bearing_load import bearing_column


def measure_bore(basis,center,radius):
    mesh=basis.mesh
    triangles=mesh.p[:,mesh.facets[:,mesh.boundary_facets()]]
    r=np.linalg.norm(triangles[:2]-center[:,None,None],axis=0)
    faces=(np.max(abs(r-radius),axis=0)<2e-5)&(np.ptp(triangles[2],axis=0)>1e-6)
    if not np.any(faces):
        raise ValueError("The active housing mesh has no matching guide bore")
    z=triangles[2][:,faces]
    intervals=sorted(zip(z.min(axis=0),z.max(axis=0)))
    lo,hi=intervals[0]
    for lower,upper in intervals[1:]:
        if lower>hi+1e-6:
            raise ValueError("Discontinuous active guide face")
        hi=max(hi,upper)
    return lo,hi


def own_guides(basis,geometry,clock,gap,lift,peer_rows,band_fraction=1/3):
    if not 0.<band_fraction<=.5:
        raise ValueError("The two bearing bands must lie in distinct ends of the guide")
    t=np.deg2rad(clock);pose=np.array([[np.cos(t),np.sin(t),0.],[np.sin(t),-np.cos(t),0.],[0.,0.,-1.]])
    datum=geometry["face_z_mm"]
    total=csc_matrix((basis.N,1));rows=[]
    for peer in peer_rows:
        pin=peer["active_pin"];phi=np.deg2rad(geometry["pin_angles_deg"][pin])
        center=geometry["pitch_radius_mm"]*np.array([np.cos(phi),np.sin(phi)])
        radius=.375
        bore=measure_bore(basis,center,radius)
        pin_lo,pin_hi=np.array(geometry["pin_z_mm"][pin])+lift
        lo=max(bore[0],pin_lo);hi=min(bore[1],pin_hi)
        if hi-lo<.1:raise ValueError("Insufficient shaft overlap in its active guide")
        length=band_fraction*(hi-lo)
        bands=[(lo,lo+length),(hi-length,hi)]
        low_z,high_z=np.mean(bands,axis=1)
        force=-pose@peer["force_N"]
        moment=-pose@peer["moment_about_mesh_origin_Nmm"]+np.cross([0.,0.,2*datum+gap],force)
        desired=moment[[1,0]]*[1.,-1.]
        high_force=(desired-low_z*force[:2])/(high_z-low_z)
        for _ in range(12):
            columns=[];records=[]
            for band,f in zip(bands,(force[:2]-high_force,high_force),strict=True):
                col,info=bearing_column(basis,center,radius,bore,band,f)
                columns.append(col);records.append(info)
            actual=sum(np.array(r["moment_about_mesh_origin_Nmm"]) for r in records)
            error=moment-actual
            if max(abs(error))<2e-6:break
            high_force+=error[[1,0]]*[1.,-1.]/(high_z-low_z)
        else:raise ValueError(f"Active pin {pin} did not recover its opposing bearing moment: {error}")
        fsum=sum(np.array(r["force_N"]) for r in records)
        if max(abs(fsum-force))>1e-6:raise ValueError("Unbalanced guide-pin forces")
        total+=columns[0]+columns[1]
        rows.append(dict(active_pin=pin,center_mm=center.tolist(),measured_mesh_bore_mm=list(bore),bands_mm=bands,
                         target_wrench_mesh_origin=np.r_[force,moment].tolist(),
                         recovered_wrench_mesh_origin=np.r_[fsum,actual].tolist(),bearing=records))
    return total,rows


if __name__=="__main__":
    import argparse
    import hashlib
    import json
    from pathlib import Path
    from skfem import Basis,ElementTetP2,ElementVector,MeshTet
    from guide_bearing_load import guide_system

    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("study","joint","mesh","output"):
        parser.add_argument(name,type=Path)
    a=parser.parse_args();guide=a.study/"Loads/guide_engagement.json";rim=a.study/"Loads/rim_reactions.json"
    joint=json.loads(a.joint.read_bytes());geometry=json.loads(guide.read_bytes())["full_diameter_geometry"]
    acquisition=json.loads(rim.read_bytes());clock=joint["case"]["clock_deg"]
    gap=acquisition["measured_seat_gap_mm"];lift=acquisition["loaded_lift_mm"]
    sources=[a.mesh,a.joint,guide,rim,Path(__file__),Path(__file__).with_name("guide_bearing_load.py")]
    with np.load(a.mesh) as grid:
        body=MeshTet(grid["peer_xyz"],grid["peer_tets"],sort_t=False)
    basis=Basis(body,ElementVector(ElementTetP2()),intorder=2)
    w=np.array(joint["requested_wrench"]);cases=[]
    for share in (None,0,1,2):
        _,wrench,peer=guide_system(basis,geometry,float(clock),gap,lift,w[:3],w[3:],share)
        for band in (.25,1/3,.5):
            _,rows=own_guides(basis,geometry,float(clock),gap,lift,peer,band)
            recovered=sum(np.array(r["recovered_wrench_mesh_origin"]) for r in rows)
            recovered[3:]-=np.cross([0.,0.,geometry["face_z_mm"]],recovered[:3])
            if max(abs(wrench-recovered))>1e-5:raise ValueError("Active and passive total guide wrenches differ")
            cases.append(dict(share="shared" if share is None else share,band_fraction=band,
                              wrench_residual=(recovered-wrench).tolist(),pins=rows))
    a.output.parent.mkdir(exist_ok=True,parents=True)
    a.output.write_text(json.dumps(dict(cases=cases,inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
        scope="Local guide force and couple equilibrium; three equivalent bore locations on the single-hook mesh, excluding housing stress."),indent=2))
