"""Transfer the solved rotor thrust reactions back onto the actual cap and backing surfaces."""
import numpy as np
from scipy.sparse import csc_matrix
from shapely import Point,Polygon,STRtree

from distributed_stops import integrated_stops


def housing_blocks(columns,front_fields,hook_count,solve):
    """Condense the welded housing exactly onto stop quadrature points and front pressures."""
    dofs=np.unique(columns.indices)
    # Thousands of quadrature points interpolate the same, much smaller set
    # of housing DOFs. One unit-load solution per DOF spans all stop loads.
    from scipy.sparse import eye
    units=eye(columns.shape[0],format="csc")[:,dofs]
    influence=np.empty((len(dofs),len(dofs)))
    for j in range(0,len(dofs),8):
        sl=slice(j,j+8)
        influence[:,sl]=solve(units[:,sl])[dofs]
    if np.max(abs(influence-influence.T))>1e-7:
        raise ValueError("Own housing thrust responses violate Maxwell reciprocity")
    shape=columns[dofs]
    seat=(shape.T@((influence+influence.T)*.5))@shape
    cross=np.pad((columns.T@front_fields).T,((hook_count,0),(0,0)))
    return cross,seat


def seat_columns(rotor,rb,body,bb,cap,back,with_geometry=False):
    master,T,sign,gaps,area=integrated_stops(rotor,rb,cap,back,26.)
    # Quadratic interpolation reproduces the rotor's undeformed XYZ exactly.
    local=(T@rb.doflocs[:,master].T)*sign[:,None]
    theta=np.deg2rad(26.)
    trig=np.array([[np.cos(theta),np.sin(theta)],[-np.sin(theta),np.cos(theta)]])
    xy=local[:,:2]@trig
    level=local[:,2]+.70+sign*gaps
    facets=body.boundary_facets()
    nodes=body.facets[:,facets].T
    xyz=body.p.T[nodes]
    center=xyz.mean(axis=1)
    inside=body.p.T[body.t[:,body.f2t[0,facets]].T].mean(axis=1)
    normal=np.cross(xyz[:,1]-xyz[:,0],xyz[:,2]-xyz[:,0])
    normal*=np.sign(np.einsum("ij,ij->i",normal,center-inside))[:,None]
    planar=np.ptp(xyz[:,:,2],axis=1)<1e-6
    groups={}
    for side,z in sorted(set(zip(sign,np.round(level,5)))):
        ids=np.flatnonzero(planar&(abs(center[:,2]-z)<1e-5)&(normal[:,2]*side<0))
        polys=[Polygon(xyz[i,:,:2]) for i in ids]
        if not len(ids):
            raise ValueError(f"No exposed stationary seat at z={z}, rotor normal {side}")
        groups[side,z]=(STRtree(polys),ids)
    row=[];col=[];values=[];projection=[]
    for j,(point,s,z) in enumerate(zip(xy,sign,np.round(level,5),strict=True)):
        tree,idx=groups[s,z]
        x=Point(point)
        k=int(tree.nearest(x))
        poly=tree.geometries[k]
        # A straight mesh chord can trim the true curved STEP boundary. Stamp
        # this shift and check its effect on the resultant below.
        shift=float(poly.distance(x))
        projection.append(shift)
        if shift>1e-10:
            from shapely.ops import nearest_points
            point=np.array(nearest_points(poly,x)[0].coords[0])
        i=idx[k];triangle=xyz[i]
        bary=np.linalg.solve(np.vstack((triangle[:,:2].T,np.ones(3))),np.r_[point,1.])
        edges=body.f2e[:,facets[i]]
        pairs=[np.flatnonzero(np.isin(nodes[i],body.edges[:,e])) for e in edges]
        weights=np.r_[bary*(2*bary-1),[4*bary[a]*bary[b] for a,b in pairs]]
        dofs=np.r_[bb.nodal_dofs[2,nodes[i]],bb.edge_dofs[2,edges]]
        row.extend(dofs);col.extend([j]*6);values.extend(s*weights)
    result=(csc_matrix((values,(row,col)),shape=(bb.N,len(sign))),sign,xy,np.array(projection))
    return (*result,level,area) if with_geometry else result


def apply_transfer(columns,sign,xy,projection,R,basis):
    load=columns@R
    active=R>1e-6
    arm=np.c_[xy,np.zeros(len(sign))]
    physical=np.c_[np.zeros_like(xy),sign*R]
    requested=np.r_[physical.sum(axis=0),np.cross(arm,physical).sum(axis=0)]
    components=np.stack(basis.split_indices())
    recovered=load[components].T
    locations=basis.doflocs[:,components[0]].T
    actual=np.r_[recovered.sum(axis=0),np.cross(locations,recovered).sum(axis=0)]
    if max(abs(requested[:3]-actual[:3]))>1e-5 or max(abs(requested[3:]-actual[3:]))>.025:
        raise ValueError(f"Stationary thrust mapping lost force or moment: {actual-requested}")
    if max(projection[active],default=0.)>.025:
        raise ValueError("An engaged rotor stop does not land on the meshed housing face")
    record=dict(engaged_stops=int(sum(active)),upper_thrust_N=R[sign>0].sum(),lower_thrust_N=R[sign<0].sum(),
        max_loaded_mesh_projection_mm=float(max(projection[active],default=0.)),applied_wrench=actual.tolist(),
        requested_wrench=requested.tolist())
    return csc_matrix(load[:,None]),record
