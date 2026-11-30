"""In-plane curved-beam screen of the machined cam ring. Units are N, mm and MPa."""
import csv
from pathlib import Path

import numpy as np


def section(angle):
    dz = 0.0005
    z = np.arange(-1.77 + dz / 2, -0.72, dz)
    outer = np.where(z >= -1.00, 6.16, 6.32)
    inner = np.full_like(outer, 5.63)
    groove = np.zeros(z.shape, dtype=bool)
    for sector in (0, 120, 240):
        # Unwrap the follower slot and the wing clearance separately.
        phi = (angle - sector + 10 + 180) % 360 - 180
        if -2 <= phi <= 77:
            center = -1.59 + .70 * np.clip((30 - phi) / 30, 0, 1)
            float_room = .145 * np.clip((5 - abs(phi)) / 3, 0, 1)
            groove |= (z >= center - .164) & (z <= center + .164 + float_room)
        phi = (angle - sector + 180) % 360 - 180
        if -44.4 <= phi <= 61.4:
            low = -1.765 + .70 * np.clip((-14.4 - phi) / 30, 0, 1) - .027
            high = -1.425 + .70 * np.clip((16.4 - phi) / 30, 0, 1) + .027
            high += .13 * np.clip((-9.0 - phi) / 4, 0, 1)
            inner = np.where((z >= low) & (z <= high + .033), np.maximum(inner, 5.74), inner)
            inner = np.where((z >= low) & (z <= high), np.maximum(inner, 6.035), inner)
    width = outer - inner
    first_moment = (outer**2 - inner**2) / 2
    second_moment = (outer**3 - inner**3) / 3
    for rivet in (71, 311):
        phi = np.radians(angle - rivet)
        offset = 5.895 * np.sin(phi)
        if abs(offset) >= .215 or np.cos(phi) < 0:
            continue
        center = 5.895 * np.cos(phi)
        half_width = np.sqrt(.215**2 - offset**2)
        low = np.maximum(inner, center - half_width)
        high = np.minimum(outer, center + half_width)
        width -= np.maximum(0, high - low)
        first_moment -= np.where(high > low, (high**2 - low**2) / 2, 0)
        second_moment -= np.where(high > low, (high**3 - low**3) / 3, 0)
    keep = ~groove
    area = np.sum(width[keep]) * dz
    centroid = np.sum(first_moment[keep]) * dz / area
    inertia = np.sum(second_moment[keep]) * dz - area * centroid**2
    modulus = inertia / max(6.32 - centroid, centroid - 5.63)
    return area, modulus, inertia


def screen():
    radius = 5.975
    modulus = 200_000
    torque = 6.55
    count = 360
    angles = np.deg2rad(np.arange(count))
    xy = radius * np.column_stack((np.cos(angles), np.sin(angles)))
    system = np.zeros((3*count, 3*count))
    elements = []
    section_angles = np.arange(0., 360., .2)
    sections = np.array([section(a) for a in section_angles])
    for i in range(count):
        j = (i + 1) % count
        area, strength, inertia = sections[round((i + .5) / .2)]
        length = np.linalg.norm(xy[j] - xy[i])
        c, s = (xy[j] - xy[i]) / length
        frame = np.array([[c,s,0],[-s,c,0],[0,0,1]])
        rotation = np.kron(np.eye(2), frame)
        axial = modulus * area / length
        b = modulus * inertia / length**3
        half = b * 6 * length
        end = b * 2 * length**2
        local = np.array([
            [axial,0,0,-axial,0,0], [0,12*b,half,0,-12*b,half],
            [0,half,2*end,0,-half,end], [-axial,0,0,axial,0,0],
            [0,-12*b,-half,0,12*b,-half], [0,half,end,0,-half,2*end],
        ])
        idx = np.r_[np.arange(3*i, 3*i+3), np.arange(3*j, 3*j+3)]
        elements.append((idx, local @ rotation, area, strength))
        system[np.ix_(idx,idx)] += rotation.T @ local @ rotation
    fixed = np.r_[np.arange(3*71,3*71+3), np.arange(3*311,3*311+3)]
    free = np.setdiff1d(np.arange(3*count), fixed)
    shares = [(1/3,1/3,1/3), (1,0,0), (0,1,0), (0,0,1)]
    phases = range(-10,21,2)
    load = np.zeros((3*count, len(shares)*len(phases)))
    for k, share in enumerate(shares):
        for n, phase in enumerate(phases):
            for index, weight in enumerate(share):
                a = (phase + 120*index) % count
                direction = np.array([-np.sin(angles[a]), np.cos(angles[a])])
                load[3*a:3*a+2,k*len(phases)+n] = weight * torque / radius * direction
    u = np.zeros_like(load)
    u[free] = np.linalg.solve(system[np.ix_(free,free)], load[free])
    stress = []
    for idx, stiffness, area, strength in elements:
        force = stiffness @ u[idx]
        stress.append(abs(force[0])/area + np.maximum(abs(force[2]),abs(force[5]))/strength)
    peak_stress = np.max(stress, axis=0)
    radial = np.max(abs(np.cos(angles)[:,None]*u[0::3] + np.sin(angles)[:,None]*u[1::3]), axis=0)
    with Path(__file__).with_suffix('.csv').open('w', newline='') as out:
        writer = csv.writer(out)
        writer.writerow(['torque_Nmm','followers_loaded','min_section_mm2','peak_in_plane_stress_MPa','peak_radial_motion_mm'])
        for k, name in enumerate(('equal','first','second','third')):
            select = slice(k * len(phases), (k + 1) * len(phases))
            writer.writerow([torque, name, sections[:,0].min(), peak_stress[select].max(), radial[select].max()])


if __name__ == '__main__':
    screen()

