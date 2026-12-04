"""Static screening of the OE lug and 4 mm shank; dimensions in mm and loads in N."""
from pathlib import Path
import csv,math
OUT=Path(__file__).resolve().parent
m=.600;design_force=1.5*9.80665*m; face=53.56
# Baseline uncertainty on the mass properties of the eventual compact hardware.
arm=99.91+5.;pin_spacing=8.;hole=2.7;pin=2.5;thick=4.;width=10.
with (OUT/"lug_strength.csv").open("w",encoding="utf-8-sig",newline="") as f:
 w=csv.writer(f);w.writerow(["case","Fmax_N","Mface_Nmm","M4mm_shank_Nmm","M_lug_Nmm","shank_nominal_VM_screen_MPa","pin_force_xy_upper_N","pin_double_shear_MPa","lug_hole_bearing_MPa","lug_edge_shear_MPa","lug_net_section_MPa","twist_contact_pair_demand_N"])
 for name,force,mface in [
  ("flat_stance_one_land",design_force,9.88*design_force),
  ("two_supported_force_and_couple",math.hypot(8,2),math.hypot(20,10)),
  ("one_peer_gravity_5deg",design_force,design_force*(99.91*math.sin(math.radians(5))+5)),
  ("one_peer_gravity_all",design_force,design_force*arm),
 ]:
  Mbeam=mface+force*math.sqrt((face-31)**2+2**2+3.25**2)
  Mlug=mface+force*math.sqrt((face-18)**2+2**2+3.25**2)
  # Square shank, worst cross-axis bending and Saint-Venant torsion envelopes.
  sigma=force/16+math.sqrt(2)*Mbeam/(4**3/6)
  tau=Mbeam/(.208*4**3)+1.5*force/16
  P=force+Mlug/pin_spacing
  w.writerow([name,force,mface,Mbeam,Mlug,math.hypot(sigma,math.sqrt(3)*tau),P,
              P/(2*math.pi*pin**2/4), P/(pin*thick),P/(2*thick*(width/2-hole/2)),
              P/((width-hole)*thick),Mlug/6])
