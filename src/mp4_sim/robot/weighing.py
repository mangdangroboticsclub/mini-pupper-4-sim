"""A robot's masses file from kitchen scales: the whole robot's centre of mass from its weighings, and the base's centre of
mass that gives the model that whole-robot centre of mass (``docs/ROBOTS.md``, "How the measured data were measured").

The weighings, the robot holding its calibrated stand on two scales:

- **level**, the front pair of feet on one scale and the rear pair on the other (``front_g``, ``rear_g``): the centre of
  mass along x, between the feet's contact points;
- **level, sideways**, the left pair and the right pair (``left_g``, ``right_g``): along y;
- **one end raised** on a block (``raised_mm``) with the feet still on the scales (``raised_front_g``,
  ``raised_rear_g``; the rear end raised): its height, from how much of the weight moves to the lower end.

Each pair of readings is used as a fraction of its own sum, so a scale's offset or a reading of the whole robot that
differs by a few grams does not bias the result; ``total_g`` (the robot on one scale) is the mass the model gets.
A weighing that was not made is ``None``: its coordinate is taken from ``fallback_com_m`` and reported as such.

    python -m mp4_sim.robot.weighing --robot sku4q --total 424 --front 203 --rear 180 \\
        --fallback-robot sku1 --note "unit 1" --out sku4q_masses_424g.json

``solve`` returns the masses file (``robot.model.masses``): the servo modules' and legs' weighed masses (one module
66.82 g, one leg's thigh and calf 6.5 g, the same modules and legs on every robot), the base takes the rest, and the
base's centre of mass is set so that the model at the stand has the whole-robot centre of mass found here.
"""
from __future__ import annotations

import argparse
import json
import tempfile
from pathlib import Path

import numpy as np

from mp4_sim import robots

MODULE_KG = 0.06682          # one MD-300-150 servo module, weighed (the SKU2's and the SKU1's)
LEG_KG = 0.0065              # one leg's thigh and calf, weighed
LEGS = ("FR", "FL", "RR", "RL")
FOOT_RADIUS_M = 0.0055       # the model's default foot sphere (robot.model.FOOT_RADIUS_M), the one the weighings use


def _template(robot, total_kg: float) -> dict:
    return {"robot": robots.get(robot).name, "total_kg": float(total_kg), "module_kg": MODULE_KG, "leg_kg": LEG_KG,
            "base_com_x_m": 0.0, "base_com_y_m": 0.0, "base_com_dz_m": 0.0}


def stand_model(robot, masses: dict, foot_radius_m: float | None = None):
    """The model with ``masses`` at the robot's stand, the base level at the origin: (model, data, feet contact points
    (4, 3) in the base frame, FR FL RR RL)."""
    from mp4_sim.robot import model as rm
    legs = rm.Legs(robot=robots.get(robot).name) if foot_radius_m is None else \
        rm.Legs(robot=robots.get(robot).name, foot_radius_m=foot_radius_m)
    with tempfile.TemporaryDirectory() as tmp:     # get_spec applies a masses file: give it these (its dz is relative)
        p = Path(tmp) / "masses.json"
        p.write_text(json.dumps(masses))
        m = rm.get_spec(legs=legs, masses_json=str(p)).compile()
    d = rm.stand_data(m, legs.robot)
    base = m.body("base").id
    rb = d.xmat[base].reshape(3, 3)
    feet = []
    for leg in LEGS:
        g = m.geom(f"{leg}_foot")
        c = rb.T @ (d.geom_xpos[g.id] - d.xpos[base])
        feet.append(c - np.array([0.0, 0.0, float(m.geom_size[g.id][0])]))      # the sphere's lowest point
    return m, d, np.asarray(feet)


def whole_com(m, d) -> np.ndarray:
    """The whole robot's centre of mass in the base frame (m)."""
    base = m.body("base").id
    return d.xmat[base].reshape(3, 3).T @ (d.subtree_com[base] - d.xpos[base])


def com_from_scales(feet: np.ndarray, front_g=None, rear_g=None, left_g=None, right_g=None, raised_mm=None,
                    raised_front_g=None, raised_rear_g=None, fallback_com_m=None,
                    foot_radius_m: float = FOOT_RADIUS_M) -> tuple[np.ndarray, dict]:
    """The whole robot's centre of mass in the base frame (m) from the weighings, and per axis where it came from.
    ``feet``: the four contact points (FR FL RR RL) in the base frame at the stand, of foot spheres of
    ``foot_radius_m``: tilted on the block, the robot turns about the spheres' centres and each foot's load acts below
    its centre."""
    fb = None if fallback_com_m is None else np.asarray(fallback_com_m, float)
    xf, xr = feet[:2, 0].mean(), feet[2:, 0].mean()
    yl, yr = feet[[1, 3], 1].mean(), feet[[0, 2], 1].mean()
    zc = feet[:, 2].mean() + float(foot_radius_m)     # the foot spheres' centres: tilted, the robot pivots about them
    com, how = np.zeros(3), {}
    if front_g is not None and rear_g is not None:
        com[0] = xr + (xf - xr) * front_g / (front_g + rear_g)
        how["x"] = f"level, front/rear {front_g}/{rear_g} g"
    elif fb is not None:
        com[0], how["x"] = fb[0], "fallback"
    else:
        raise ValueError("x: the front/rear weighing or a fallback is needed")
    if left_g is not None and right_g is not None:
        com[1] = yr + (yl - yr) * left_g / (left_g + right_g)
        how["y"] = f"level, left/right {left_g}/{right_g} g"
    elif fb is not None:
        com[1], how["y"] = fb[1], "fallback"
    else:
        raise ValueError("y: the left/right weighing or a fallback is needed")
    if None not in (raised_mm, raised_front_g, raised_rear_g, front_g, rear_g):
        span = xf - xr
        th = np.arcsin(float(raised_mm) / 1000.0 / span)          # the rear raised: nose down by th
        f0 = front_g / (front_g + rear_g)
        f1 = raised_front_g / (raised_front_g + raised_rear_g)
        # moments about the rear foot's centre, along the ground: f * span * cos(th) = dx * cos(th) + dz * sin(th),
        # dz the centre of mass's height above the feet's centres
        dz = (f1 - f0) * span / np.tan(th)
        com[2] = zc + dz
        how["z"] = f"rear raised {raised_mm} mm, front/rear {raised_front_g}/{raised_rear_g} g"
    elif fb is not None:
        com[2], how["z"] = fb[2], "fallback"
    else:
        raise ValueError("z: the raised weighing or a fallback is needed")
    return com, how


def solve_base_com(robot, total_kg: float, com_target_m) -> dict:
    """The masses file (without ``source``) whose model at the stand has the whole-robot centre of mass
    ``com_target_m`` (base frame, m)."""
    target = np.asarray(com_target_m, float)
    masses = _template(robot, total_kg)
    m, d, _ = stand_model(robot, masses)
    mb = float(m.body_mass[m.body("base").id])
    # the whole robot's centre of mass is linear in the base's: move the base's by (target - now) * M / m_base
    for _ in range(3):
        m, d, _ = stand_model(robot, masses)
        err = target - whole_com(m, d)
        k = float(m.body_mass.sum()) / mb
        masses["base_com_x_m"] += float(err[0] * k)
        masses["base_com_y_m"] += float(err[1] * k)
        masses["base_com_dz_m"] += float(err[2] * k)
    m, d, _ = stand_model(robot, masses)
    resid = float(np.abs(whole_com(m, d) - target).max())
    if resid > 1e-7:
        raise RuntimeError(f"the base's centre of mass did not converge ({resid:.2e} m)")
    for k in ("base_com_x_m", "base_com_y_m", "base_com_dz_m"):
        masses[k] = round(masses[k], 7)
    return masses


def solve(robot, total_g: float, front_g=None, rear_g=None, left_g=None, right_g=None, raised_mm=None,
          raised_front_g=None, raised_rear_g=None, fallback_robot=None, note: str = "") -> dict:
    """The robot's masses file from its weighings (module docstring). ``fallback_robot``: a robot whose measured
    whole-robot centre of mass (base frame) stands in for a coordinate not weighed."""
    total_kg = float(total_g) / 1000.0
    _, _, feet = stand_model(robot, _template(robot, total_kg))
    fb = None
    if fallback_robot is not None:
        fr = robots.get(fallback_robot)
        fm, fd, _ = stand_model(fr, json.loads(fr.masses_path.read_text()))
        fb = whole_com(fm, fd)
    com, how = com_from_scales(feet, front_g, rear_g, left_g, right_g, raised_mm, raised_front_g, raised_rear_g, fb)
    out = solve_base_com(robot, total_kg, com)
    if front_g is not None and rear_g is not None:
        out["front_pair_kg"] = round(total_kg * front_g / (front_g + rear_g), 6)
        out["rear_pair_kg"] = round(total_kg * rear_g / (front_g + rear_g), 6)
    from mp4_sim.robot import model as rm
    height = float(com[2] + rm.stand_geometry(rm.Legs(robot=robots.get(robot).name))["base_z_m"])
    fallback = [a for a, v in how.items() if v == "fallback"]
    out["whole_com_mm"] = {"x": round(float(com[0]) * 1000, 2), "y": round(float(com[1]) * 1000, 2),
                           "z": round(float(com[2]) * 1000, 2), "height_above_floor": round(height * 1000, 2)}
    out["source"] = (
        f"weighed: total {total_g} g; " + "; ".join(f"{a}: {v}" for a, v in how.items() if v != "fallback")
        + (f"; {', '.join(fallback)} not weighed: the {robots.get(fallback_robot).name.upper()}'s measured whole-robot "
           f"centre of mass stands in (provisional)" if fallback else "")
        + f". The whole robot's centre of mass (base frame, at the contract's stand, the 5.5 mm foot sphere's contact "
          f"points): x {com[0] * 1000:+.2f} mm, y {com[1] * 1000:+.2f} mm, z {com[2] * 1000:+.2f} mm ({height * 1000:.2f} mm "
          f"above the floor). A servo module {MODULE_KG * 1000:.2f} g and a leg's thigh and calf {LEG_KG * 1000:.1f} g as "
          f"on the SKU2; the base's centre of mass (base_com_*) solved by mp4_sim.robot.weighing so that the model at "
          f"the contract's stand has this whole-robot centre of mass." + (f" {note}" if note else ""))
    out["provisional"] = [f"centre of mass {a}" for a in fallback]
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    robots.add_args(ap)
    ap.add_argument("--total", type=float, required=True, help="the whole robot, g")
    for k in ("front", "rear", "left", "right", "raised-front", "raised-rear"):
        ap.add_argument(f"--{k}", type=float, help=f"the {k.replace('-', ' ')} pair, g")
    ap.add_argument("--raised-mm", type=float, help="the block under the rear feet, mm")
    ap.add_argument("--fallback-robot", choices=robots.ROBOTS, help="a robot whose measured centre of mass stands in "
                    "for a coordinate not weighed")
    ap.add_argument("--note", default="")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    out = solve(a.robot, a.total, a.front, a.rear, a.left, a.right, a.raised_mm, a.raised_front, a.raised_rear,
                a.fallback_robot, a.note)
    Path(a.out).write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out["whole_com_mm"]), "->", a.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
