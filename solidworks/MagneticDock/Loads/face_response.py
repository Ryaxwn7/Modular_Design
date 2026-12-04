"""Condense a finished tolerance sweep for designing the two manufactured receiver lands."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def vertex_vectors(basis,u,E,nu):
    """Six deviatoric components scaled so their Euclidean norm equals vertex von Mises stress."""
    grad=basis.interpolate(u).grad
    strain=(grad+grad.swapaxes(0,1))*.5
    mean=np.trace(strain,axis1=0,axis2=1)/3.
    for k in range(3):
        strain[k,k]-=mean
    extrapolate=np.linalg.inv(np.vstack((1.-basis.X.sum(axis=0),basis.X)))
    dev=np.einsum("ijeg,gv->ijev",strain,extrapolate)*(np.sqrt(1.5)*E/(1+nu))
    return np.stack((dev[0,0],dev[1,1],dev[2,2],np.sqrt(2)*dev[0,1],
                     np.sqrt(2)*dev[1,2],np.sqrt(2)*dev[2,0]),axis=-1)


def export(output,study,hashes,labels,centers,peer,areas,gaps,Cp,C0,rotor,fields,pb,ncap,E,nu,*,solved=None):
    count=len(areas)
    cells=rows(study/"contact_cells.csv")
    baseline=rows(study/"mating_contact.csv")
    old=json.loads((study/"inputs.json").read_bytes())
    # The study used the same physical inputs, cell order, error profiles and
    # mesh. The optional response exporter itself can postdate the study.
    for name,value in hashes.items():
        if name!="mating_contact.py" and old.get(name)!=value:
            raise ValueError("Baseline finite element input differs: "+name)
    if len(labels)!=len(baseline) or len(cells)!=count*len(labels):
        raise ValueError("Incomplete baseline pressure data")
    H=[]; offsets=[]; forces=[]
    chosen=set()
    cap=pb.with_elements(np.arange(ncap))
    # Keep all governing baseline vertices plus subsurface points below each
    # land cell so newly loaded regions also enter the design objective.
    mesh=pb.mesh
    centroids=mesh.p[:,mesh.t[:,:ncap]].mean(axis=1).T
    tree=cKDTree(centroids)
    for z in (53.15,53.20,53.25):
        _,ids=tree.query(np.column_stack((peer,np.full(count,z))),k=2)
        chosen.update(ids.ravel())
    comparison=[]
    prefixes=[]
    for i,(label,gap) in enumerate(zip(labels,gaps,strict=True)):
        subset=cells[i*count:(i+1)*count]
        expected=baseline[i]
        if any(row["profile"]!=label for row in subset) or expected["profile"]!=label:
            raise ValueError("The error profile sequence changed")
        xy=np.array([[float(c["x"]),float(c["y"])] for c in subset])
        recorded_area=np.array([float(c["area_mm2"]) for c in subset])
        if np.max(abs(xy-centers))>1e-6 or np.max(abs(recorded_area-areas))>1e-7:
            raise ValueError("The projected CAD pressure cells changed")
        a=np.array([float(c["axial_N"]) for c in subset])
        if solved is None and "shear_distribution_weight_N" not in subset[0]:
            raise ValueError("This combined-load study predates stored shear weights. Recompute its nine physical states with --sizing-response.")
        traction=np.r_[a,[float(c["shear_distribution_weight_N"]) for c in subset]] if solved is None else solved[i]
        deflection,tangent=rotor(traction,True)
        at=gap+deflection[:count]+(Cp+C0)[:count]@traction
        engaged=a>.015
        if np.ptp(at[engaged])>4e-5 or at.min()<at[engaged].mean()-4e-5:
            # An unloaded journal direction can retain a different rigid pose
            # after the preceding profile. Restore the *coupled* equilibrium,
            # then independently compare its forces, gaps and receiver stress.
            new,restored,_=rotor.simultaneous(a,Cp+C0,gap,float(a.sum()))
            mismatch=max(abs(new-a))
            if mismatch>.003:
                raise ValueError(f"{label}: restored normal pressure differs by {mismatch:g} N per cell")
            traction=restored
            deflection,tangent=rotor(traction,True)
            at=gap+deflection[:count]+(Cp+C0)[:count]@traction
            if np.ptp(at[engaged])>4e-5 or at.min()<at[engaged].mean()-4e-5:
                raise ValueError(f"{label}: active spread {np.ptp(at[engaged]):g} mm, open-face violation {at[engaged].mean()-at.min():g} mm")
        full=Cp+tangent
        h=full[:count,:count]+full[:count,count:]
        H.append(h);offsets.append(at-h@a);forces.append(a)
        disp=fields@traction
        values=np.linalg.norm(vertex_vectors(cap,disp,E,nu),axis=-1)
        vm=values.max(axis=1)
        ei,vi=np.unravel_index(values.argmax(),values.shape)
        point=mesh.p[:,mesh.t[vi,ei]]
        target=np.array([float(expected["cap_vertex_"+k+"_mm"]) for k in "xyz"])
        reported=float(expected["cap_vertex_MPa"])
        if abs(vm.max()-reported)>2.:
            from vertex_stress import peak
            checked=peak(pb,disp,E,nu,np.arange(ncap))
            prefixes.append(dict(profile=label,recorded_MPa=reported,replayed_MPa=vm.max(),
                                 independent_MPa=checked[0],independent_xyz=checked[2]))
        comparison.append(dict(profile=label,recorded_MPa=reported,replayed_MPa=vm.max(),
            recorded_xyz=target.tolist(),replayed_xyz=point.tolist(),recorded_element=int(expected["cap_vertex_tet"]),
            replayed_element=int(ei),replay_at_recorded_element_MPa=vm[int(expected["cap_vertex_tet"])]))
        chosen.update(np.argpartition(vm,-75)[-75:])
    ids=np.array(sorted(chosen))
    local=pb.with_elements(ids)
    response=np.empty((len(ids),4,6,count),dtype=np.float32)
    for j in range(count):
        response[:,:,:,j]=vertex_vectors(local,fields[:,j]+fields[:,count+j],E,nu)
    output.mkdir(exist_ok=True,parents=True)
    (output/"baseline_replay.json").write_text(json.dumps(dict(profiles=comparison,disagreements=prefixes),indent=2))
    np.savez_compressed(output/"surface_response.npz",labels=labels,xy=centers,peer=peer,area=areas,
        tangent=H,offset=offsets,baseline=forces,element=ids,stress=response)
    source_files=[study/"inputs.json",study/"parameters.json",study/"contact_cells.csv",
                  study/"mating_contact.csv",Path(__file__),Path(__file__).with_name("mating_contact.py")]
    (output/"surface_response.json").write_text(json.dumps(dict(
        sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files},
        cells=count,receiver_elements=len(ids),profiles=labels,baseline_replayed=not prefixes,model_sha256=old["model.json"],
        scope="Linearized support state for each baseline error profile and original contact normals. "
              "Candidate receiver contours must be manufactured in CAD and fully remeshed for acceptance."),indent=2))
    if prefixes:
        raise ValueError("The pressure-to-stress replay differs from the original; see baseline_replay.json before sizing")
