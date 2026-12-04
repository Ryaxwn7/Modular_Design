"""Simultaneous rotor-stop and paired-face equilibrium through unloaded journal play."""
import numpy as np
from scipy.linalg import solve


def equilibrate(S,B,T,gaps,stiffness,u0,a0,compliance,face_gap,load):
    n=len(a0)
    m=len(u0)
    normal=B[:,:n]
    applied=normal+B[:,n:]
    D=compliance[:n,:n]+compliance[:n,n:]
    scale=max(1e-6,float(np.median(np.diag(D))))
    # With a prescribed shear/normal ratio the load columns and the normal
    # displacement rows differ. A nonsymmetric Newton matrix preserves both.
    u=u0.copy()
    a=a0.copy()
    approach=float(np.average(face_gap+normal.T@u+D@a,weights=np.maximum(a,1e-12)))
    def residual(u,a,approach,smooth,linearize=False):
        pen=T@u-gaps
        mass=S@u-applied@a+T.T@(stiffness*np.maximum(pen,0.))
        slack=(face_gap+normal.T@u+D@a-approach)/scale
        hyp=np.sqrt(a*a+slack*slack+2*smooth*smooth)
        complement=a+slack-hyp
        r=np.r_[mass,complement,a.sum()-load]
        if not linearize:return r
        J=np.zeros((m+n+1,m+n+1),order="F")
        J[:m,:m]=S
        add=(T.T@T.multiply((stiffness*(pen>0))[:,None])).tocoo()
        J[add.row,add.col]+=add.data
        # Stabilize the Newton increment in a currently free rigid direction.
        # Absolute residuals below are evaluated without this diagonal.
        ii=np.arange(m)
        J[ii,ii]+=1e-7
        J[:m,m:m+n]=-applied
        w=(1-slack/hyp)/scale
        J[m:m+n,:m]=w[:,None]*normal.T
        J[m:m+n,m:m+n]=w[:,None]*D
        jj=np.arange(n)+m
        J[jj,jj]+=1-a/hyp
        J[m:m+n,-1]=-w
        J[-1,m:m+n]=1.
        return r,J

    for smooth in (.04,.004,.0002,1e-7):
        for _ in range(100):
            r,J=residual(u,a,approach,smooth,True)
            if np.max(abs(r))<max(2e-7,.002*smooth):break
            d=solve(J,-r,check_finite=False,overwrite_a=True,assume_a="gen")
            # A free journal may move to the opposite flank in this same step.
            # Backtrack on both sets of equations, retaining the full backlash.
            merit=r@r
            step=1.
            while step>1e-10:
                trial=residual(u+step*d[:m],a+step*d[m:m+n],approach+step*d[-1],smooth)
                if trial@trial < merit*(1.-1e-4*step):break
                step*=.5
            if step<=1e-10:raise ValueError(f"Coupled stop/face Newton line search: {np.max(abs(r)):.3g} N")
            u+=step*d[:m];a+=step*d[m:m+n];approach+=step*d[-1]
        else:raise ValueError(f"Coupled stop/face Newton iteration limit at {smooth} N")
    a=np.maximum(a,0.)
    gap=face_gap+normal.T@u+D@a
    engaged=a>1e-5
    error=max(np.ptp(gap[engaged]),gap[engaged].max()-gap.min())
    if np.max(abs(residual(u,a,approach,1e-7)))>3e-6 or error>2e-5 or abs(a.sum()-load)>1e-5:
        raise ValueError("Unbalanced simultaneous journal and face contact")
    return u,a,error
