"""Recover the maximum element-side elastic stress in affine quadratic tetrahedra."""
import numpy as np


def peak(basis,u,E,nu,elements=None):
    # P2 displacement on a straight tet gives an affine strain tensor.
    # Interpolate the tensor before taking its von Mises norm. That norm is
    # convex, so the maximum over a tetrahedron is attained at a vertex.
    barycentric=np.vstack((1-basis.X.sum(axis=0),basis.X))
    if barycentric.shape!=(4,4):
        raise ValueError("Expected a four-point tetrahedral quadrature")
    extrapolate=np.linalg.inv(barycentric)
    indices=np.arange(basis.mesh.nelements) if elements is None else np.asarray(elements)
    best=None
    for start in range(0,len(indices),2048):
        block=indices[start:start+2048]
        gradient=basis.with_elements(block).interpolate(u).grad
        strain=(gradient+gradient.swapaxes(0,1))*.5
        trace=np.trace(strain,axis1=0,axis2=1)/3
        for i in range(3):strain[i,i]-=trace
        dev=np.einsum("ijeg,gv->ijev",strain,extrapolate)* (E/(1+nu))
        vm2=1.5*np.einsum("ijev,ijev->ev",dev,dev)
        e,v=np.unravel_index(np.argmax(vm2),vm2.shape)
        value=float(np.sqrt(vm2[e,v]))
        if best is None or value>best[0]:
            elem=int(block[e])
            node=basis.mesh.t[v,elem]
            best=(value,elem,basis.mesh.p[:,node].tolist())
    return best
