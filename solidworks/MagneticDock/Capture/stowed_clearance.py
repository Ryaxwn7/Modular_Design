"""Conservative separating-plane bounds for two identical, potentially projecting hook sets."""
import math


def clearance(gap, lateral, tilt, roll, geometry):
    if not 0<=tilt<math.pi/2:
        raise ValueError("Approach requires opposing face normals")
    c,s=math.cos(tilt),math.sin(tilt)
    center=geometry["center_radius_mm"]
    tip_r=geometry["tip_circle_radius_mm"]
    tip_z=geometry["tip_height_mm"]
    axial=geometry["axial_mount_allowance_each_mm"]
    radial=geometry["radial_mount_allowance_each_mm"]
    bulk=geometry["bulk_radius_height_mm"]
    # Rotation about any horizontal tilt axis shifts an XY position by at most
    # R*(1-cos(tilt)) + |z|*sin(tilt).  The tips lie above their local datum.
    drift=(center+tip_r+radial)*(1-c)+(tip_z+axial)*s
    delta=abs((math.pi/3+roll+math.pi/3)%(2*math.pi/3)-math.pi/3)
    tip_xy=2*center*math.sin(delta/2)-2*(tip_r+radial)-lateral-drift
    up_tip=tip_z+axial
    tilted_tip=up_tip*c+(center+tip_r+radial)*s
    up_bulk=max(z for _,z in bulk)+axial
    tilted_bulk=max((z+axial)*c+(r+radial)*s for r,z in bulk)
    vertical=gap-max(up_tip+tilted_bulk,up_bulk+tilted_tip,up_bulk+tilted_bulk)
    # Positive separation along either the face normal or an in-plane axis
    # excludes tip-to-tip contact. Non-tip pairs are checked independently.
    return min(vertical,max(tip_xy,gap-up_tip-tilted_tip))
