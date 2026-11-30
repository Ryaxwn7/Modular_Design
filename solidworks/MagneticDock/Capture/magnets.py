"""Magnet-to-magnet wrench for identical six-pole feet (mm, N, N mm, T)."""
from __future__ import annotations

import csv
from functools import lru_cache
from pathlib import Path

import numpy as np
from magpylib.core import magnet_cylinder_axial_Bfield
from numpy.polynomial.legendre import leggauss
from scipy.spatial.transform import Rotation

MU0 = 4e-7 * np.pi
OUT = Path(__file__).resolve().parent


@lru_cache(maxsize=32)
def disk_rule(order: int) -> tuple[np.ndarray, np.ndarray]:
    # Integrate in radius and azimuth. Stagger angles to avoid coincident rim samples.
    q, w = leggauss(order)
    r = (q + 1) / 2
    angles = 2 * np.pi * (np.arange(4 * order) + .5) / (4 * order)
    xy = np.stack([r[:, None] * np.cos(angles), r[:, None] * np.sin(angles)], axis=-1)
    area = np.repeat(w * r * np.pi / len(angles), len(angles))
    return xy.reshape(-1, 2), area


def wrench(x=0., y=0., gap=0., tilt=0., twist=0., heading=0., *, diameter=2., height=1.,
           remanence=1.37, recess=.30, pitch_radius=2.55, order=7, phase=0.,
           fixed_xy_error=0., moving_xy_error=0., fixed_br_scale=1., moving_br_scale=1.,
           per_pole=False) -> np.ndarray:
    """A at z<=0. B faces A, with 60-degree index, plus tilt and twist errors."""
    rot = Rotation.from_euler("z", heading, degrees=True).as_matrix()
    tilt_matrix = rot @ Rotation.from_euler("y", tilt, degrees=True).as_matrix() @ rot.T
    b_pose = tilt_matrix @ Rotation.from_euler("z", twist+60, degrees=True).as_matrix() @ np.diag([1.,-1.,-1.])
    centers_angle = np.deg2rad(phase + np.arange(6)*60)
    centers = pitch_radius * np.column_stack((np.cos(centers_angle), np.sin(centers_angle)))
    signs = (-1.)**np.arange(6)
    xy, area = disk_rule(order)
    radius = diameter/2
    moving_centers=centers+moving_xy_error
    local_face_xy = (moving_centers[:,None,:] + radius*xy).reshape(-1,2)
    obs = np.concatenate([np.column_stack((local_face_xy, np.full(len(local_face_xy), z)))
                          for z in (-recess,-recess-height)])
    center = np.asarray([x,y,gap])
    obs = obs @ b_pose.T + center
    z = (obs[:,2]+recess+height/2)/radius
    if min(z) <= height/(2*radius):
        raise ValueError("magnet disks may interpenetrate")
    field = np.zeros_like(obs)
    for a, sign in zip(centers+fixed_xy_error, signs*fixed_br_scale, strict=True):
        dr = obs[:,:2]-a
        rr = np.linalg.norm(dr,axis=1)
        br, _, bz = magnet_cylinder_axial_Bfield(np.full(len(rr),height/(2*radius)),rr/radius,z)
        field[:,:2] += sign*br[:,None]*np.divide(dr,rr[:,None],out=np.zeros_like(dr),where=rr[:,None]>1e-14)
        field[:,2] += sign*bz
    weights = ((signs*moving_br_scale)[:,None]*area).ravel()
    force = field * (np.r_[weights,-weights]*radius**2 * 1e-6 * remanence**2/MU0)[:,None]
    if per_pole:
        return force.reshape(2,6,-1,3).sum(axis=(0,2))
    return np.r_[force.sum(axis=0),np.cross(obs-center,force).sum(axis=0)]


def main() -> None:
    cases = []
    for gap in (0,.10,.20,.35,.50,.75,1.,1.5,2.,3.):
        for d,h,br,recess,label in ((1.90,.90,1.37,.35,"weak"),(2.,1.,1.395,.30,"nominal"),
                                    (2.10,1.10,1.42,.25,"strong")):
            cases.append((label,0.,0.,gap,0.,0.,0.,d,h,br,recess))
    # Test joint pose errors with both outer tilt-edge directions and roll polarity.
    for gap in (.25,.50,1.0):
        for offset in (0.,.15,.35,.60):
            for heading in (0,30,60):
                x,y = offset*np.array([np.cos(np.deg2rad(heading)), np.sin(np.deg2rad(heading))])
                for tilt in (-1.,1.):
                    for twist in (-5.,5.):
                        cases.append(("misaligned_weak",x,y,gap,tilt,twist,heading,1.90,.90,1.37,.35))
    with (OUT/"magnetic_wrench.csv").open("w",newline="",encoding="utf8") as f:
        writer=csv.writer(f)
        writer.writerow("case x_mm y_mm gap_mm tilt_deg twist_deg heading_deg diameter_mm height_mm Br_T recess_each_mm Fx_N Fy_N Fz_N Mx_Nmm My_Nmm Mz_Nmm".split())
        for row in cases:
            label,x,y,gap,tilt,twist,bearing,d,h,br,recess=row
            w=wrench(x,y,gap,tilt,twist,bearing,diameter=d,height=h,remanence=br,recess=recess)
            writer.writerow((*row,*w))
    for kw in ({},dict(x=.35,gap=.5,tilt=1,twist=5),dict(diameter=2.1,height=1.1,remanence=1.42,recess=.25)):
        coarse=wrench(**kw,order=7)
        fine=wrench(**kw,order=13)
        np.testing.assert_allclose(coarse,fine,rtol=.007,atol=.002)
    nominal=wrench(gap=.5)
    assert nominal[2]<0 and np.linalg.norm(nominal[[0,1,3,4,5]])<1e-8
    assert wrench(x=.35,gap=.5)[0]<0 and wrench(gap=.5,twist=5)[5]<0
    assert wrench(gap=.5,twist=60)[2]>0
    with (OUT/"magnet_retention.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("pose pole Fx_N Fy_N Fz_N design_resultant_N bottom_bond_mean_MPa side_bond_mean_MPa".split())
        # Bottom face and wetted side are checked separately at minimum diameter;
        # count only half the nominal bonded area and apply a 1.5 force factor.
        for label,pose in [("seated",{}),("at_pilots",dict(gap=.15,x=.025,twist=.45)),
                           ("approach",dict(gap=.55,x=.35,tilt=1,twist=5)),("ejected",dict(gap=.3335))]:
            kw=dict(diameter=2.10,height=1.10,remanence=1.42,recess=.25,**pose)
            poles=wrench(**kw,per_pole=True)
            np.testing.assert_allclose(poles.sum(0),wrench(**kw)[:3],atol=2e-10)
            for idx,force in enumerate(poles,1):
                design=1.5*np.linalg.norm(force)
                w.writerow([label,idx,*force,design,design/(.5*np.pi*.95**2),design/(.5*np.pi*1.9*.90)])
    print("Finite-cylinder force/torque, pole reversal, symmetry and quadrature checks passed", len(cases))


if __name__=="__main__":
    main()

