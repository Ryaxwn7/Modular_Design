"""Paired finite contact areas cut from the two stationary receiver front faces."""
import numpy as np
from shapely import Polygon,union_all

import mating_contact as mate


def front_columns(basis,clock,offset,sectors):
    R=mate.rotation(clock)@np.diag([1.,-1.])
    own=mate.pressure_facets(basis.mesh,basis,mate.FACE,np.eye(2),np.zeros(2),upward=True,whole_face=True)
    # Convert receiver mesh points to stationary active-foot coordinates.
    peer=mate.pressure_facets(basis.mesh,basis,mate.FACE,R.T,-R.T@np.array(offset),upward=True,whole_face=True)
    faces=[union_all([row[0] for row in side],grid_size=1e-8) for side in (own,peer)]
    common=faces[0].intersection(faces[1])
    patches=[]; rows=[]
    for i in range(sectors):
        theta=np.linspace(2*np.pi*i/sectors,2*np.pi*(i+1)/sectors,7)
        ray=np.column_stack((np.cos(theta),np.sin(theta)))
        radii=(0.,3.75,5.35,6.10,6.53,7.)
        for inner,outer in zip(radii,radii[1:]):
            sector=Polygon(np.vstack((outer*ray,inner*ray[::-1])) if inner else np.vstack((outer*ray,[0.,0.])))
            trimmed=common.intersection(sector)
            pieces=[trimmed] if trimmed.geom_type=="Polygon" else getattr(trimmed,"geoms",[])
            for area in pieces:
                if area.geom_type!="Polygon" or area.area<.002:
                    continue
                x,y=area.centroid.coords[0]
                patches.append(area)
                rows.append(dict(site_deg=360*i/sectors,land="stationary_front",sign=-1.,
                                 x_mm=x,y_mm=y,area_mm2=area.area,reference_gap_mm=0.))
    if sum(p.area for p in patches)<.999*common.area:
        raise ValueError("Stationary face discretization lost more than 0.1% of the measured common area")
    parts=[-mate.cell_weights(faces,patches,basis.N) for faces in (own,peer)]
    for i,col in enumerate(parts):
        values=np.column_stack([-(col.T@basis.doflocs[k]) for k in (0,1)])
        if i:
            values=values@R.T+offset
        if np.max(abs(values-np.array([p.centroid.coords[0] for p in patches])))>1e-5:
            raise ValueError("Coordinated stationary face meshes lost the pressure moment")
    return *parts,rows
