"""Resolve cell loads along a measured contact normal plus prescribed in-plane traction."""
from types import SimpleNamespace

import numpy as np
from scipy.sparse import coo_matrix, hstack, vstack
from shapely import STRtree

from rotor_contact import dog_sidewalls


class ContactIterationLimit(ValueError):
    pass


def mean_slopes(land,patches):
    tree=STRtree([row[0] for row in land])
    result=np.zeros((len(patches),2))
    for i,patch in enumerate(patches):
        for j in tree.query(patch):
            overlap=patch.intersection(land[j][0]).area
            if overlap:
                result[i]+=overlap/patch.area*land[j][4]
    return result


def vector_columns(P,xy,include_z):
    p=P.tocoo()
    if np.any(p.row%3!=2):
        raise ValueError("Cell loads must use interleaved vector displacement dofs")
    row=[p.row-2,p.row-1];col=[p.col,p.col]
    value=[p.data*xy[p.col,0],p.data*xy[p.col,1]]
    if include_z:
        row.append(p.row);col.append(p.col);value.append(p.data)
    return coo_matrix((np.concatenate(value),(np.concatenate(row),np.concatenate(col))),shape=P.shape).tocsc()


def traction_columns(Pa,Pp,fa,fp,patches,M,master,shear):
    if master=="receiver":
        normal=mean_slopes(fp,patches)
    elif master=="hook":
        normal=-mean_slopes(fa,patches)
    else:
        normal=np.zeros((len(patches),2))
    xy=np.broadcast_to(shear,normal.shape)
    a=vector_columns(Pa,normal,True)
    p=vector_columns(Pp,-normal@M.T,True)
    if np.any(shear):
        a=hstack((a,vector_columns(Pa,xy,False)),format="csc")
        p=hstack((p,vector_columns(Pp,-xy@M.T,False)),format="csc")
    return a,p


def supported_dofs(mesh,basis,master,T,gaps,areas,angle,hub_gap,key_depths=(.08,.08)):
    walls=dog_sidewalls(mesh,basis,SimpleNamespace(turn=26.,position=angle,key_depths=key_depths))
    x=np.array([item[0] for item in walls])
    n=np.array([item[1] for item in walls])
    dofs=np.unique(np.r_[master,x,x+1])
    t=T.tocoo()
    A=coo_matrix((t.data,(t.row,np.searchsorted(dofs,master[t.col]))),shape=(T.shape[0],len(dofs)))
    W=coo_matrix((n.T.ravel(),(np.tile(np.arange(len(x)),2),np.searchsorted(dofs,np.r_[x,x+1]))),
                 shape=(len(x),len(dofs)))
    return (dofs,vstack([A,W],format="csr"),np.r_[gaps,[hub_gap if item[3]==6 else .045 for item in walls]],
            np.r_[areas,[item[2] for item in walls]])


def solve_profile(solver,area,Cp,C0,rotor,gap,load,with_shear):
    if not with_shear:
        alpha,res=solver(area,Cp,C0,rotor,gap,load)
        return alpha,alpha,res
    # Fix an in-plane traction distribution for each normal-contact solve.
    # Iterate until tangential traction follows the recovered normal force.
    n=len(area)
    beta=load*area/area.sum()
    alpha=beta.copy()
    for _ in range(10):
        def normal_state(a,with_tangent):
            d,H=rotor(np.r_[a,beta],with_tangent)
            return d[:n],H[:n,:n]
        shifted=gap+(Cp[:n,n:]+C0[:n,n:])@beta
        try:
            alpha,res=solver(area,Cp[:n,:n],C0[:n,:n],normal_state,shifted,load)
        except ContactIterationLimit:
            # The direct search below can cross this changing active set.
            break
        if np.linalg.norm(alpha-beta,1)<.003:
            return alpha,np.r_[alpha,beta],res
        beta=.65*alpha+.35*beta
    return rotor.simultaneous(alpha,Cp+C0,gap,load)
