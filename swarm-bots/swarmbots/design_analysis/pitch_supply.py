"""Resistive screening of the CF12-6 branch through the MMC118-S06."""

from __future__ import annotations

from math import inf, isfinite

COPPER_AWG32_OHM_PER_M_20C = 0.538
COPPER_AWG28_OHM_PER_M_20C = 0.213
COPPER_TEMPERATURE_COEFFICIENT = 0.00393
RING_RATING_A = 1.0

# MOFLON's ring colors are physical identities. The net names are this harness's allocation.
RING_NETS = (
    (1, "black", "GND"), (2, "red", "VP"), (3, "yellow", "DATA"),
    (4, "green", "GND"), (5, "blue", "VP"), (6, "white", "NC"),
)


def parallel_rail(total_a: float, paths_ohm: tuple[float, ...]) -> tuple[tuple[float, ...], float]:
    """Return branch currents and rail drop. An open path uses infinity."""
    if any(value <= 0 or not (isfinite(value) or value == inf) for value in paths_ohm):
        raise ValueError("Path resistances must be positive or open")
    conductance = tuple(1 / value for value in paths_ohm)
    rail_conductance = sum(conductance)
    if rail_conductance == 0:
        raise ValueError("At least one path on each rail must conduct")
    drop = total_a / rail_conductance
    return tuple(drop * value for value in conductance), drop

S08_ADDITIONAL_NETS = ((7, "orange", "VP"), (8, "purple", "GND"))


def pitch_voltage(
    total_a: float, supply_v: float, positive: tuple[float, ...], ground: tuple[float, ...], pigtail_ohm: float,
) -> dict:
    """Estimate the load voltage and current per contact at a specified demand."""
    if not all(isfinite(value) and value >= 0 for value in (total_a, supply_v, pigtail_ohm)):
        raise ValueError("Current, voltage and pigtail resistance must be finite and nonnegative")
    vp_a, vp_drop = parallel_rail(total_a, positive)
    gnd_a, gnd_drop = parallel_rail(total_a, ground)
    max_a = max((*vp_a, *gnd_a))
    drop = vp_drop + gnd_drop + total_a * 2 * pigtail_ohm
    return {
        "load_a": total_a, "vp_ring_a": vp_a, "gnd_ring_a": gnd_a, "max_ring_a": max_a,
        "within_ring_rating": max_a <= RING_RATING_A,
        "loop_drop_v": drop, "plug_voltage_v": supply_v - drop,
        "plug_ground_rise_v": gnd_drop + total_a * pigtail_ohm,
    }


def wire_screen(pigtail_length_mm: float) -> dict:
    """Compare equal, ±20% and single-open current paths with two or three rings per rail."""
    if not isfinite(pigtail_length_mm) or pigtail_length_mm <= 0:
        raise ValueError("Pigtail length must be finite and positive")
    cases = {}
    for temperature_c in (20, 60):
        factor = 1 + COPPER_TEMPERATURE_COEFFICIENT * (temperature_c - 20)
        lead = COPPER_AWG32_OHM_PER_M_20C * 0.140 * factor
        pigtail = COPPER_AWG28_OHM_PER_M_20C * pigtail_length_mm / 1000 * factor
        equal = (lead, lead)
        mismatched = (lead * 0.8, lead * 1.2)
        opened = (inf, lead)
        s08_mismatched = (*mismatched, lead * 1.2)
        cases[str(temperature_c)] = {
            "balanced": [pitch_voltage(a, 7.4, equal, equal, pigtail) for a in (0.3, 0.9, 1.5, 2.0)],
            "mismatched": [pitch_voltage(a, 7.4, mismatched, mismatched, pigtail) for a in (0.9, 1.5, 2.0)],
            "single_positive_open": [pitch_voltage(a, 7.4, opened, equal, pigtail) for a in (0.9, 1.5)],
            "s08_mismatched": [pitch_voltage(a, 7.4, s08_mismatched, s08_mismatched, pigtail) for a in (1.5, 2.0)],
            "s08_positive_open_and_mismatched": pitch_voltage(2.0, 7.4, (*mismatched, inf), s08_mismatched, pigtail),
        }
    return {"r13_leads_mm": [80, 60], "pigtail_length_mm": pigtail_length_mm, "wire_only_by_temperature_c": cases}
