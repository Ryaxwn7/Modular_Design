"""Active-set complementary-energy solution for the elastically supported moving lock rotor."""
import numpy as np
from scipy.linalg import cho_factor,cho_solve,eigh
from scipy.optimize import linprog


def solve_joint(S,B,T,stop_gap,stiffness,initial_state,flexibility,gap,A,wrench,housing=None):
    n=B.shape[1]
    eig,V=eigh(S,driver="evd")
    rigid=eig<eig[-1]*1e-10
    # Axial support DOFs have three rigid modes: axial translation and both tilts.
    if np.sum(rigid)!=3 or np.min(eig)<-eig[-1]*1e-10:
        raise ValueError(f"Unexpected free-rotor stiffness modes: {eig[:6]}")
    modes=V[:,rigid]
    flexible=V[:,~rigid]/np.sqrt(eig[~rigid])
    def map_forces(v):
        return np.column_stack((v.T@B,-(T@v).T))
    F=map_forces(flexible)
    D=F.T@F
    D[:n,:n]+=flexibility
    if housing is not None:
        # The stationary front-to-front block is already present in flexibility.
        # The two off-diagonal blocks do work on both faces of the same housing.
        front_stop,stop_stop=housing
        D[:n,n:]+=front_stop
        D[n:,:n]+=front_stop.T
        D[n:,n:]+=stop_stop
    stops=np.arange(n,D.shape[0])
    D[stops,stops]+=1./stiffness
    H=np.vstack((np.pad(A,((0,0),(0,len(stops)))),map_forces(modes)))
    d=np.r_[wrench,np.zeros(modes.shape[1])]
    scale=np.max(abs(H),axis=1)
    H/=scale[:,None];d/=scale
    g=np.r_[gap,stop_gap]
    seed=linprog(g,A_eq=H,b_eq=d,bounds=(0.,None),method="highs")
    if not seed.success:
        raise ValueError("The unilateral faces and stops cannot carry this applied wrench")
    x=seed.x
    active=x>1.e-10
    if np.linalg.matrix_rank(H[:,active])<len(d):
        # Bring in a spanning set to resolve the initially unloaded rigid modes.
        from scipy.linalg import qr
        active[qr(H,pivoting=True,mode="economic")[2][:len(d)]]=True
    for iteration in range(2*len(x)):
        idx=np.flatnonzero(active)
        W=H[:,idx]
        K=cho_factor(D[np.ix_(idx,idx)],lower=True)
        U=cho_solve(K,W.T)
        y=cho_solve(K,g[idx])
        lam=np.linalg.lstsq(W@U,d+W@y,rcond=1e-13)[0]
        target=U@lam-y
        if np.max(abs(W@target-d))>3e-7:
            raise ValueError("The active-set trial dropped a required wrench direction")
        below=target < -1e-9
        if np.any(below):
            old=x[idx[below]]
            step=np.min(old/(old-target[below]))
            x[idx]+=step*(target-x[idx])
            remove=idx[below][x[idx[below]]<=1e-9]
            x[remove]=0.;active[remove]=False
            continue
        x[idx]=np.maximum(0.,target)
        grad=g+D[:,idx]@x[idx]-H.T@lam
        candidates=np.flatnonzero(~active & (grad < -2e-9))
        if not len(candidates):
            break
        # The most negative reduced gap violates nonpenetration. A single
        # entering column preserves feasibility on degenerate opposing faces.
        active[candidates[np.argmin(grad[candidates])]]=True
    else:
        raise ValueError("Complementary-energy contact active set did not settle")
    lam/=scale
    u=flexible@(F@x)-modes@lam[len(wrench):]
    force=x[:n];q=lam[:len(wrench)]
    slack=gap+B.T@u+flexibility@force-A.T@q
    seat_motion=np.zeros_like(stop_gap)
    if housing is not None:
        slack+=front_stop@x[n:]
        seat_motion=front_stop.T@force+stop_stop@x[n:]
    physical_reaction=stiffness*np.maximum(T@u-stop_gap-seat_motion,0.)
    balance=S@u-B@force+T.T@physical_reaction
    if (np.max(abs(balance))>3e-6 or np.max(abs(A@force-wrench))>3e-6
            or np.min(slack)<-2e-5 or np.max(abs(slack[force>1e-5]),initial=0.)>2e-5
            or np.max(abs(physical_reaction-x[n:]))>3e-6):
        raise ValueError(f"Complementary solution violates contact equilibrium: rotor {np.max(abs(balance)):.3g}, "
                         f"stop {np.max(abs(physical_reaction-x[n:])):.3g}, minimum gap {np.min(slack):.3g}")
    return u,force,q,slack,seat_motion
