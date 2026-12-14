"""The Mini Pupper 4Q (``sku4q``): the SKU1's legs on the 4Q's body, its calibration, joint limits and weighed masses,
the URDF and the generator's record (``cad/sku_4q/build_sku4q.py``)."""
import json
import math
import re
import warnings

import mujoco
import numpy as np
import pytest

from mp4_sim import limits as L
from mp4_sim import paths, robots
from mp4_sim.calibration import Contract, contract_path
from mp4_sim.robot import model, sku, weighing
from mp4_sim.robot.model import DISPLAY_GEOM, Legs

Q = Legs(robot="sku4q")
REPORT = paths.PACKAGE.parents[1] / "cad" / "sku_4q" / "build_report.json"
PINNED = pytest.mark.skipif(mujoco.__version__ != "3.7.0", reason="hashes pinned with MuJoCo 3.7.0")
# compiled-model hashes (MuJoCo 3.7.0): its own masses; the walker's options (sku2_masses.json stands for its own); mesh
SKU4Q_HASHES = {
    "default": "fdc730b7fb9a99a1147ed8881fdc713315581e065b9cc4179950bb5cab7b23de",
    "walker": "4f66f6a6ba3a30883337ce8118b3dd22c04913f84991a86ee27e491646c4d488",
    "walker_mesh": "01e52c5f1efa14946772e39f25af10fb7712c5676f89733cebb9c18916a262ec",
}
# the offsets read in the web app (Settings > Calibration), per leg (abduction, hip, knee)
APP_OFFSETS = {"FL": (9, 10, 6), "FR": (-5, 13, 20), "RL": (-4, 15, -11), "RR": (-4, -6, 2)}



def test_every_robots_scene_opens_in_mujoco_as_it_is():
    """scene.xml loads with MuJoCo alone (the viewer, `python -m mujoco.viewer`), every mesh it names defined: the
    4Q's ghost body once named a mesh of the SKU1's (get_spec removes that body, so training never saw it)."""
    for sku in ("sku_1", "sku_2", "sku_4q"):
        m = mujoco.MjModel.from_xml_path(str(paths.ASSETS / sku / "scene.xml"))
        assert m.nkey == 1 and m.nbody == 27, sku

def test_registry_and_names():
    assert robots.ROBOTS == ("sku2", "sku1", "sku4q") and robots.get("sku4q") is robots.SKU4Q
    r = robots.SKU4Q
    for p in (r.xml, r.scene_xml, r.servo_map_json, r.contract_json, r.limits_json, r.limits_sha256_file,
              r.hip_envelope_json, r.imu_mount_json, r.noise_json, r.masses_path):
        assert p.is_file(), p
    assert r.masses_for(None) == "sku4q_masses_424g.json" and model.masses_path(None, "sku4q") == r.masses_path
    with pytest.warns(UserWarning, match="SKU2 default"):
        assert r.masses_for("sku2_masses.json") == "sku4q_masses_424g.json"
    assert contract_path("sku4q") == r.contract_json
    assert all(sku.resolve_sku(n).name == "sku_4q" for n in ("sku4q", "sku_4q", "4q", "SKU-4Q"))
    assert sku.resolve_sku("sku4q").urdf_path.is_file()
    assert len(r.provisional) == 3 and r.to_meta()["robot"] == "sku4q"


def test_files_match_their_recorded_hashes():
    out = robots.check_files("sku4q")
    assert sum(1 for k in out if k.startswith("parts/")) == len(list((robots.SKU4Q.dir / "parts").iterdir()))
    assert robots.SKU4Q.limits_sha256_file.read_text().split() == [paths.sha256(robots.SKU4Q.limits_json),
                                                                   "sku4q_joint_limits.json"]


def test_calibration_is_the_units_offsets_on_the_sku1s_stand():
    c, c1 = Contract.load(robot="sku4q"), Contract.load(robot="sku1")
    d, d1 = (json.loads(robots.get(r).contract_json.read_text()) for r in ("sku4q", "sku1"))
    for k in ("servo_order", "stand_policy_rad", "tendon_coefs", "geometry"):
        assert d[k] == d1[k], k
    legs = ("FR", "FL", "RR", "RL")                               # servo order
    assert c.offsets_deg.tolist() == [float(v) for leg in legs for v in APP_OFFSETS[leg]]
    for f in ("signs", "stand_rel_rad", "stand_joint_rad", "joint_order", "policy_targets"):
        assert np.array_equal(np.asarray(getattr(c, f)), np.asarray(getattr(c1, f))), f
    assert np.abs(c.servo_deg_from_dd(c.stand_dd)).max() < 0.5        # the stand is each servo's zero
    assert np.all((c.stand_dd > 1000) & (c.stand_dd < 2100))          # mid-track


def test_limits_are_the_sku1s_at_the_4qs_calibration():
    j, j1 = L.load(robot="sku4q"), L.load(robot="sku1")
    assert L.limits_contract_check(robot="sku4q")["match"]
    assert L.physical_ranges(robot="sku4q") == L.physical_ranges(robot="sku1")
    r4, r1 = L.joint_ranges(robot="sku4q"), L.joint_ranges(robot="sku1")
    assert r4.keys() == r1.keys() and all(np.allclose(r4[k], r1[k]) for k in r1)
    c = Contract.load(robot="sku4q")
    for leg, leg1 in zip(j["legs"], j1["legs"]):
        i = model.LEGS.index(leg["leg"])
        assert leg["stand_dd"] == c.stand_dd[3 * i:3 * i + 3].tolist()
        s = leg["signs_dd_to_phys"]["hip_fwd"]
        sdd = leg["stand_dd"]
        assert leg["hip_track_end_range"] == sorted([s * -sdd[1] / 10, s * (3100 - sdd[1]) / 10])
        assert leg["knee_servo_track_dd_deg"] == [-sdd[2] / 10, (3100 - sdd[2]) / 10]
        for k in ("abd_out_range", "knee_fold_range", "hip_free_abd_range", "model_joint_range_rad"):
            assert leg[k] == leg1[k], k
    assert L.hip_envelope(robot="sku4q") == L.hip_envelope(robot="sku1")


def test_masses_and_centre_of_mass():
    j = json.loads(robots.SKU4Q.masses_path.read_text())
    assert j["robot"] == "sku4q" and j["total_kg"] == 0.424
    assert j["front_pair_kg"] / j["total_kg"] == pytest.approx(203 / 383, abs=1e-6)
    m = model.get_spec(legs=Q).compile()
    assert abs(m.body_mass.sum() - 0.424) < 1e-12
    d = model.stand_data(m, "sku4q")
    com = d.subtree_com[m.body("base").id] - d.xpos[m.body("base").id]
    assert com[0] == pytest.approx(0.00427, abs=1e-5)                 # front-heavy: 203 / 180 g
    assert com[1] == pytest.approx(-0.0001, abs=1e-5)                 # left/right 220 / 220 g: the midline
    assert com[2] + model.stand_geometry(Q)["base_z_m"] == pytest.approx(0.06593, abs=1e-5)


@PINNED
def test_compiled_models_are_pinned():
    from test_models import WALKER, model_hash
    assert model_hash(model.get_spec(legs=Q).compile()) == SKU4Q_HASHES["default"]
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        assert model_hash(model.get_spec(**WALKER, legs=Q).compile()) == SKU4Q_HASHES["walker"]
        m = model.get_spec(**WALKER, legs=Legs(foot="mesh", robot="sku4q")).compile()
    assert model_hash(m) == SKU4Q_HASHES["walker_mesh"]


def _leg_table(m):
    out = {}
    for i in range(m.nbody):
        b = m.body(i)
        if b.name.split("_")[0] in model.LEGS:
            pos = b.pos.copy()
            if b.name.endswith("_hip"):
                pos[0] = 0.0                                      # the hips' x: the body's length
            out[b.name] = (pos.round(9).tolist(), b.quat.tolist(), b.mass.tolist(), b.ipos.tolist(), b.inertia.tolist())
    for i in range(m.njnt):
        j = m.joint(i)
        out["joint", j.name] = (j.axis.tolist(), j.pos.tolist(), j.damping.tolist(), j.armature.tolist())
    for i in range(m.ntendon):
        out["tendon", m.tendon(i).name] = (m.wrap_prm[m.tendon_adr[i]:m.tendon_adr[i] + m.tendon_num[i]].tolist())
    for g in range(m.ngeom):
        if m.geom_bodyid[g] and m.body(m.geom_bodyid[g]).name != "base":
            out["geom", g] = (int(m.geom_type[g]), m.geom_size[g].tolist(), m.geom_pos[g].tolist())
    return out


def test_the_legs_are_the_sku1s_and_the_hips_100_1_mm_apart():
    m4, m1 = (model.get_spec(legs=Legs(robot=r)).compile() for r in ("sku4q", "sku1"))
    assert _leg_table(m4) == _leg_table(m1)
    fr, rr = (m4.body(f"{x}_hip").pos[0] for x in ("FR", "RR"))
    assert fr == pytest.approx(0.050051, abs=1e-9) and rr == pytest.approx(-0.050051, abs=1e-9)
    g4, g1 = model.stand_geometry(Q), model.stand_geometry(Legs(robot="sku1"))
    assert g4["base_z_m"] == pytest.approx(g1["base_z_m"], abs=1e-9)  # the same stand height
    col = [(m4.geom_size[g].round(6).tolist(), m4.geom_pos[g].round(6).tolist()) for g in range(m4.ngeom)
           if m4.geom_bodyid[g] == m4.body("base").id and (m4.geom_contype[g] or m4.geom_conaffinity[g])]
    assert col == [([0.074, 0.0396, 0.0156], [0.0, 0.0, 0.002])]


def test_stands_for_2_s_on_flat_ground():
    from test_models import _stand_sim
    z, tilt, d = _stand_sim(Q)
    assert tilt < 0.5 and d.ncon == 4
    assert z == pytest.approx(model.stand_geometry(Q)["base_z_m"], abs=0.001)


def test_display_box_holds_the_head():
    trimesh = pytest.importorskip("trimesh")
    v = np.vstack([trimesh.load(robots.SKU4Q.dir / "parts" / f"{n}.stl", force="mesh").vertices
                   for n in ("base_display", "base_screen")])
    pos, quat, half = model.display_box_frame("sku4q")
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, quat)
    assert np.all(np.abs((v - pos) @ R.reshape(3, 3)) <= half + 1e-9)
    m = model.get_spec(legs=Q, display_collision=True, self_collision=True, limits=True).compile()
    g = m.geom(DISPLAY_GEOM)
    assert math.isclose(2 * math.degrees(math.acos(g.quat[0])), 55.0, abs_tol=1e-9)


def test_visual_meshes_have_no_mass_or_contact():
    vis, bare = (model.get_spec(strip_visuals=s, legs=Q).compile() for s in (False, True))
    assert np.array_equal(vis.body_mass, bare.body_mass)
    names = {vis.mesh(int(vis.geom_dataid[g])).name for g in range(vis.ngeom) if vis.geom_type[g] == 7}
    assert {"base_unoq_pcb", "base_expansion_pcb", "base_display", "base_screen", "base_screen_face"} <= names
    for g in range(vis.ngeom):
        if vis.geom_type[g] == 7 and vis.mesh(int(vis.geom_dataid[g])).name.startswith("base_"):
            assert vis.geom_contype[g] == 0 and vis.geom_conaffinity[g] == 0


def test_urdf_matches_the_model():
    u = sku.resolve_sku("sku4q").urdf_path.read_text()
    hips = re.findall(r'name="([a-z_]+)_hip_joint"\s*type="continuous">\s*<origin\s*xyz="(-?[0-9.]+) ', u)
    assert len(hips) == 4 and all(abs(abs(float(x)) - 0.050051) < 1e-12 for _, x in hips)
    masses = [float(x) for x in re.findall(r'<mass\s*value="([^"]+)"', u)]
    assert len(masses) == 13 and sum(masses) == pytest.approx(0.424, abs=1e-6)
    meshes = set(re.findall(r'package://sku_4q/meshes/([A-Za-z_]+\.STL)', u))
    assert meshes and all((robots.SKU4Q.dir / "meshes" / f).is_file() for f in meshes)
    assert "ASX00083" not in u and "camera" not in u.lower().replace("no media carrier or camera", "")


def test_generator_report_agrees_with_the_package():
    if not REPORT.is_file():
        pytest.skip("not a source checkout")
    r = json.loads(REPORT.read_text())
    assert r["hip_x_m"] == 0.050051
    assert max(r["hip_axis_residual_mm"].values()) < 0.1 and max(r["module_fit_rms_mm"].values()) < 1.0
    assert tuple(r["display_box"]["centre_m"]) == robots.SKU4Q_DISPLAY_BOX[0]
    assert r["display_box"]["pitch_deg"] == robots.SKU4Q_DISPLAY_BOX[1]
    assert tuple(r["display_box"]["half_m"]) == robots.SKU4Q_DISPLAY_BOX[2]
    assert r["base_box"]["top_z_m"] == robots.SKU4Q.top_z_m
    assert {"ASX00083-step", "asm20_asm", "底座2.0", "1"} <= set(r["excluded"])


def test_weighing_reproduces_the_sku1s_and_the_4qs_masses_files():
    # the SKU1's weighings (sku1_masses_413g.json's source) give its shipped file
    out = weighing.solve("sku1", 413.4, 185.1, 233.0, 210.8, 195.6, 43.5, 311.1, 101.1)
    want = json.loads(robots.SKU1.masses_path.read_text())
    for k in ("total_kg", "module_kg", "leg_kg", "base_com_x_m", "base_com_y_m", "base_com_dz_m", "front_pair_kg",
              "rear_pair_kg"):
        assert out[k] == pytest.approx(want[k], abs=2e-7), k
    assert out["whole_com_mm"] == {"x": -4.3, "y": 1.74, "z": -6.92, "height_above_floor": 65.93}
    assert out["provisional"] == []
    # the 4Q's: weighed front/rear and left/right, the SKU1's height
    out = weighing.solve("sku4q", 424, 203, 180, 220, 220, fallback_robot="sku1")
    want = json.loads(robots.SKU4Q.masses_path.read_text())
    for k in ("total_kg", "base_com_x_m", "base_com_y_m", "base_com_dz_m", "front_pair_kg", "rear_pair_kg"):
        assert out[k] == pytest.approx(want[k], abs=2e-7), k
    assert out["provisional"] == ["centre of mass z"]
    with pytest.raises(ValueError):
        weighing.solve("sku4q", 424, 203, 180, 220, 220)               # z neither weighed nor given
