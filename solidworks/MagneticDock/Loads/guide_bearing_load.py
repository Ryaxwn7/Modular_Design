"""Distribute a signed in-plane wrench through the full-diameter portions of the three dowel bores."""
import numpy as np
from scipy.sparse import csc_matrix


def clipped_triangle(z,lower,upper):
    """Barycentric polygon of the planar mesh triangle inside the physical contact depth."""
    vertices=list(np.eye(3))
    for level,sign in ((lower,1.),(upper,-1.)):
        output=[]
        for a,b in zip(vertices,vertices[1:]+vertices[:1]):
            da=sign*(a@z-level)
            db=sign*(b@z-level)
            if da>=0:
                output.append(a)
            if da*db<0:
                output.append(a+(b-a)*(da/(da-db)))
        vertices=output
    return vertices


def bearing_column(basis,center,radius,bore,depth,force):
    mesh=basis.mesh
    faces=mesh.boundary_facets()
    coords=mesh.p[:,mesh.facets[:,faces]]
    radii=np.linalg.norm(coords[:2]-center[:,None,None],axis=0)
    selected=(np.max(abs(radii-radius),axis=0)<2e-5)
    selected&=(coords[2].min(axis=0)>=bore[0]-2e-5)&(coords[2].max(axis=0)<=bore[1]+2e-5)
    quad=(np.eye(3)*.5+1./6)
    points=[];areas=[];weights=[];dof_rows=[]
    for face in faces[selected]:
        nodes=mesh.facets[:,face]
        xyz=mesh.p[:,nodes].T
        polygon=clipped_triangle(xyz[:,2],*depth)
        edges=mesh.f2e[:,face]
        pairs=[tuple(np.flatnonzero(np.isin(nodes,mesh.edges[:,edge]))) for edge in edges]
        for j in range(1,len(polygon)-1):
            corners=np.array([polygon[0],polygon[j],polygon[j+1]])
            triangle=corners@xyz
            area=np.linalg.norm(np.cross(triangle[1]-triangle[0],triangle[2]-triangle[0]))/2
            if area<=1e-12:
                continue
            shape=quad@corners
            p2=np.column_stack((shape*(2*shape-1),*[4*shape[:,i]*shape[:,k] for i,k in pairs]))
            dofs=np.column_stack((basis.nodal_dofs[:2,nodes],basis.edge_dofs[:2,edges]))
            points.extend(shape@xyz)
            weights.extend(p2)
            areas.extend([area/3]*3)
            dof_rows.extend([dofs]*3)
    if not points:
        raise ValueError("The mesh has no cylindrical facets within the measured guide engagement")
    x=np.array(points)
    directions=x[:,:2]-center
    directions/=np.linalg.norm(directions,axis=1)[:,None]
    areas=np.array(areas)
    # A cosine pressure law on the loaded half of the hole. Find the two
    # coefficients on the actual faceted surface so the applied resultant is exact.
    p=force.copy()
    for _ in range(20):
        proj=directions@p
        H=directions.T@((areas*(proj>0))[:,None]*directions)
        delta=force-H@p
        if np.linalg.norm(delta)<1e-10:
            break
        p+=np.linalg.solve(H,delta)
    else:
        raise ValueError("Cannot represent the guide force by compressive radial bore pressure")
    tractions=(areas*np.maximum(0.,directions@p))[:,None]*directions
    values=tractions[:,:,None]*np.array(weights)[:,None,:]
    column=csc_matrix((values.ravel(),(np.array(dof_rows).ravel(),np.zeros(values.size,int))),shape=(basis.N,1))
    ids=np.stack(basis.split_indices())
    nodal=column.toarray().ravel()[ids].T
    resultant=nodal.sum(axis=0)
    moment=np.cross(basis.doflocs[:,ids[0]].T,nodal).sum(axis=0)
    if np.linalg.norm(resultant[:2]-force)>1e-7 or abs(moment[2]-np.cross(np.r_[center,0.],resultant)[2])>1e-6:
        raise ValueError("Distributed quadratic bore load lost its force or moment")
    return column,dict(force_N=resultant.tolist(),moment_about_mesh_origin_Nmm=moment.tolist(),
                       integrated_bore_area_mm2=areas.sum(),pressure_peak_MPa=np.max(np.maximum(0.,directions@p)))


def guide_system(basis,geometry,clock,gap,lift,force,moment,first=None):
    """Apply the opposite forces to the receiver; return the active wrench carried by the dowels."""
    from hook_wrenches import reactions
    angle=np.deg2rad(clock)
    R=np.array([[np.cos(angle),np.sin(angle)],[np.sin(angle),-np.cos(angle)]])
    theta=np.deg2rad(geometry["bore_angles_deg"])
    centers=geometry["pitch_radius_mm"]*np.column_stack((np.cos(theta),np.sin(theta)))
    active=centers@R.T
    shares=reactions(force,moment,active,first)
    unit=active/np.linalg.norm(active,axis=1)[:,None]
    xy=shares[:,1,None]*unit+shares[:,2,None]*unit[:,::-1]*[-1.,1.]
    face=geometry["face_z_mm"]
    zflip=np.diag([1.,1.,-1.])
    zflip[:2,:2]=R
    column=csc_matrix((basis.N,1)); records=[];active_wrench=np.zeros(6)
    for i,(center,xy_force,bore) in enumerate(zip(centers,xy,geometry["bore_z_mm"],strict=True)):
        pin_directions=np.deg2rad(geometry["pin_angles_deg"])
        pin_xy=geometry["pitch_radius_mm"]*np.column_stack((np.cos(pin_directions),np.sin(pin_directions)))
        pin=int(np.argmin(np.linalg.norm(pin_xy-active[i],axis=1)))
        if np.linalg.norm(pin_xy[pin]-active[i])>1e-6:
            raise ValueError("Dowels and bores are not on a mating clock")
        shaft=geometry["pin_z_mm"][pin]
        shift=2*face+gap-lift
        interval=(max(bore[0],shift-shaft[1]),min(bore[1],shift-shaft[0]))
        f,row=bearing_column(basis,center,geometry["bore_radius_mm"],bore,interval,-R.T@xy_force)
        column+=f
        local=np.array(row["force_N"])
        active_force=-zflip@local
        # zflip includes the reflection in xy and z; its 3D determinant is +1.
        active_moment=-zflip@np.array(row["moment_about_mesh_origin_Nmm"])+np.cross([0,0,face+gap],active_force)
        active_wrench+=np.r_[active_force,active_moment]
        records.append(dict(peer_bore=i,active_pin=pin,engaged_z_mm=interval,**row))
    if np.max(abs(active_wrench[[0,1,5]]-np.r_[force[:2],moment[2]]))>1e-6:
        raise ValueError("Guide surface forces do not carry the requested in-plane wrench")
    return column,active_wrench,records
