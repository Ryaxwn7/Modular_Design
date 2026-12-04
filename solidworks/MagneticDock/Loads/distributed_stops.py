"""Integrate unilateral rotor support over the CAD seats using triangular quadrature."""
import math

import gmsh
import numpy as np
from scipy.sparse import coo_matrix
from shapely import STRtree, points, polygons

from rotor_contact import FACE


def seat_surfaces(cap,back):
    """Projected surface triangulations per axial level, in head coordinates."""
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0)
        gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ
        planes={}
        for sign,path in [(1,cap),(-1,back)]:
            solid=occ.importShapes(str(path))[0]
            occ.synchronize()
            for _,tag in gmsh.model.getBoundary([solid],oriented=False):
                box=gmsh.model.getBoundingBox(2,tag)
                if box[5]-box[2]<1.e-5:
                    key=sign,round((box[2]+box[5])/2,6)
                    planes.setdefault(key,[]).append(tag)
        gmsh.option.setNumber("Mesh.MeshSizeMax",.24)
        gmsh.option.setNumber("Mesh.MeshSizeMin",.11)
        gmsh.model.mesh.generate(2)
        tags,xyz,_=gmsh.model.mesh.getNodes()
        order=np.argsort(tags)
        coords=xyz.reshape(-1,3)[:,:2]
        trees={}
        for key,surfaces in planes.items():
            verts=np.concatenate([gmsh.model.mesh.getElementsByType(2,tag)[1] for tag in surfaces])
            tri=coords[order[np.searchsorted(tags[order],verts)]].reshape(-1,3,2)
            trees[key]=STRtree(polygons(tri))
        return trees
    finally:
        gmsh.finalize()


def integrated_stops(mesh,basis,cap,back,clock):
    facets=mesh.boundary_facets()
    vertices=mesh.facets[:,facets].T
    xyz=mesh.p.T[vertices]
    center=xyz.mean(axis=1)
    inside=mesh.p.T[mesh.t[:,mesh.f2t[0,facets]].T].mean(axis=1)
    normal=np.cross(xyz[:,1]-xyz[:,0],xyz[:,2]-xyz[:,0])
    normal*=np.sign(np.sum((center-inside)*normal,axis=1))[:,None]
    z=center[:,2]-FACE
    select=(np.ptp(xyz[:,:,2],axis=1)<1e-5)&(
        ((normal[:,2]>0)&(z>=-1.46)&(z<=-1.39))|
        ((normal[:,2]<0)&(z>=-1.74)&(z<=-1.68)&(np.linalg.norm(center[:,:2],axis=1)<3.91)))
    facets,xyz,vertices,normal=facets[select],xyz[select],vertices[select],normal[select]
    # Positive fifth-degree Dunavant rule. The interpolation also transfers
    # the integral of pressure to the quadratic tetrahedral displacement dofs.
    bary=[[1/3]*3]
    weights=[.225]
    for a,w in [(.470142064105115,.132394152788506),(.101286507323456,.125939180544827)]:
        for i in range(3):
            bary.append(np.roll([a,a,1-2*a],i));weights.append(w)
    bary=np.asarray(bary)
    weights=np.asarray(weights)
    sample=(bary@xyz).reshape(-1,3)
    sign=np.repeat(np.sign(normal[:,2]),len(bary))
    area=(abs(normal[:,2,None])/2*weights).ravel()
    t=math.radians(clock)
    xy=sample[:,:2]@np.array([[math.cos(t),math.sin(t)],[-math.sin(t),math.cos(t)]])
    probes=points(xy)
    gap=np.full(len(area),np.inf)
    for (side,level),tree in seat_surfaces(cap,back).items():
        delta=side*(level-sample[:,2]-.70)
        possible=np.flatnonzero((sign==side)&(delta>=-.00002)&(delta<.181)&(delta<gap))
        if len(possible):
            hits=tree.query(probes[possible],predicate="intersects")[0]
            ids=possible[np.unique(hits)]
            gap[ids]=np.maximum(0.,delta[ids])
    valid=np.isfinite(gap)
    if len(np.unique(sign[valid]))!=2:
        raise ValueError("Both axial support directions must have physical contact area")
    # Determine edge membership from actual global vertex pairs. Mesh facet
    # edge ordering differs across mesh formats.
    edge_dofs={tuple(sorted(edge)):dof for edge,dof in zip(mesh.edges.T,basis.edge_dofs[2])}
    local=basis.nodal_dofs[2,vertices]
    pairs=[(0,1),(1,2),(2,0)]
    edge_ids=np.array([[edge_dofs[tuple(sorted((tri[i],tri[j])))] for i,j in pairs] for tri in vertices])
    ids=np.column_stack((local,edge_ids))
    N=np.column_stack((bary*(2*bary-1),*[4*bary[:,i]*bary[:,j] for i,j in pairs]))
    values=np.broadcast_to(N,(len(facets),*N.shape)).reshape(-1,6)[valid]
    master,idx=np.unique(np.repeat(ids,len(bary),axis=0)[valid],return_inverse=True)
    T=coo_matrix(((values*sign[valid,None]).ravel(),
                  (np.repeat(np.arange(valid.sum()),6),idx.ravel())),shape=(valid.sum(),len(master))).tocsr()
    if np.max(abs(np.asarray(T.sum(axis=1)).ravel()-sign[valid]))>1e-10:
        raise ValueError("The support basis lost partition of unity")
    return master,T,sign[valid],gap[valid],area[valid]
