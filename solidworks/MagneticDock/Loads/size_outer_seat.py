"""Select six machinable outer-seat control heights against the recorded contact error profiles."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve
from scipy.optimize import minimize


BASE=np.tile([9.,19.,29.],2)


def modes(radius,angle):
    def smooth(x):
        x=np.clip(x,0.,1.)
        return x*x*(3.-2.*x)
    a=smooth((abs(angle-33.)-3.5)/6.5)
    r=smooth((radius-5.53)/.278)
    angle_weights=np.stack(((1-a)**2,2*a*(1-a),a*a),axis=-1)
    return np.concatenate(((1-r)[...,None]*angle_weights,r[...,None]*angle_weights),axis=-1)


def pressure(H,g,seed,mode):
    total=seed.sum()
    a=np.maximum(seed,0.)
    active=a>1e-7
    n=len(a)
    for _ in range(4*n):
        idx=np.flatnonzero(active)
        m=len(idx)
        K=np.empty((m+1,m+1))
        K[:m,:m]=H[np.ix_(idx,idx)]
        K[:m,m]=-1.;K[m,:m]=1.;K[m,m]=0.
        sol=solve(K,np.r_[-g[idx],total],check_finite=False)
        target=sol[:m]
        below=target< -1e-8
        if np.any(below):
            old=a[idx[below]]
            fraction=np.min(old/(old-target[below]))
            a[idx]+=fraction*(target-a[idx])
            release=idx[below][a[idx[below]]<1e-8]
            active[release]=False
            a[release]=0.
            continue
        a[idx]=np.maximum(target,0.)
        slack=g+H[:,idx]@a[idx]-sol[-1]
        open_cells=np.flatnonzero(~active & (slack< -1e-9))
        if not len(open_cells):
            diff=solve(K,np.vstack((-mode[idx],np.zeros(mode.shape[1]))),check_finite=False)[:m]
            return a,idx,diff
        active[open_cells[np.argmin(slack[open_cells])]]=True
    raise ValueError("Pressure active set failed to settle")


def run(folder,model=None,travel=None):
    metadata=json.loads((folder/"surface_response.json").read_bytes())
    base=BASE
    if model is not None:
        if hashlib.sha256(model.read_bytes()).hexdigest()!=metadata.get("model_sha256"):
            raise ValueError("Control heights and FE response must refer to the same physical baseline")
        base=np.array(json.loads(model.read_bytes())["outer_face_relief"]["control_heights_um"],dtype=float)
        if base.shape!=(6,):
            raise ValueError("Expected six measured baseline control heights")
    if travel is not None and travel<=0:
        raise ValueError("Control travel must be positive")
    bounds=[(0.,42.) if travel is None else (max(0.,v-travel),min(42.,v+travel)) for v in base]
    if not metadata["baseline_replayed"]:
        raise ValueError("The receiver response must reproduce the nine baseline peaks before sizing")
    with np.load(folder/"surface_response.npz") as data:
        peer,H,offsets,seeds,labels=(data[k] for k in ("peer","tangent","offset","baseline","labels"))
        response=data["stress"].reshape(-1,6,len(peer))
    radius=np.linalg.norm(peer,axis=1)
    angle=np.rad2deg(np.arctan2(peer[:,1],peer[:,0]))
    mode=modes(radius,angle)*(radius>5.)[:,None]/1000.
    last=None
    def evaluate(coef):
        nonlocal last
        if last is not None and np.array_equal(last[0],coef):
            return last[1:]
        values=[];derivatives=[]
        change=mode@(coef-base)
        for h,g,seed in zip(H,offsets,seeds,strict=True):
            a,idx,diff=pressure(h,g+change,seed,mode)
            stress=np.einsum("ijc,c->ij",response,a.astype(np.float32),optimize=False)
            vm=np.linalg.norm(stress,axis=1)
            peak=np.argmax(vm)
            values.append(float(vm[peak]))
            derivatives.append((stress[peak]/vm[peak])@response[peak][:,idx]@diff)
        last=(coef.copy(),np.array(values),np.array(derivatives))
        return last[1:]
    reference=evaluate(base)[0].copy()
    def constraint(x):
        return x[-1]-evaluate(x[:-1])[0]/1000.
    def jac(x):
        return np.column_stack((-evaluate(x[:-1])[1]/1000.,np.ones(len(labels))))
    def objective(x):
        return x[-1]+.000015*np.sum((x[:-1]-base)**2)
    pairs=np.array([i-j for i in np.eye(6) for j in np.eye(6) if not np.array_equal(i,j)])
    spread=np.pad(pairs,((0,0),(0,1)))
    res=minimize(objective,np.r_[base,reference.max()/1000.],jac=lambda x:np.r_[.000030*(x[:-1]-base),1.],
        bounds=bounds+[(0.,None)],constraints=[dict(type="ineq",fun=constraint,jac=jac),
        dict(type="ineq",fun=lambda x:34.-spread@x,jac=lambda x:-spread)],
        method="SLSQP",options=dict(maxiter=220,ftol=5e-7))
    chosen=np.round(res.x[:-1],1)
    prediction=evaluate(chosen)[0]
    if np.max(prediction)>=np.max(reference):
        raise ValueError("The proposed machined profile did not improve the worst receiver witness")
    (folder/"outer_seat_control.json").write_text(json.dumps(dict(
        profile_names=labels.tolist(),baseline_um=base.tolist(),chosen_um=chosen.tolist(),max_control_travel_um=travel,
        baseline_vertex_MPa=reference.tolist(),predicted_vertex_MPa=prediction.tolist(),
        optimizer_success=bool(res.success),optimizer_message=res.message,
        scope="Ranked within a fixed-mesh, locally linearized support model. Verify the actual solids, "
              "rotor stress, changed seat normals, footprint and pressure distribution on fresh meshes."),indent=2))
    print(res.message,chosen,"receiver MPa",reference.max(),prediction.max())


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--model",type=Path,help="Physical baseline that supplied the six manufactured control heights")
    parser.add_argument("--travel",type=float,help="Maximum local adjustment per control, in micrometres")
    args=parser.parse_args()
    run(args.folder,args.model,args.travel)
