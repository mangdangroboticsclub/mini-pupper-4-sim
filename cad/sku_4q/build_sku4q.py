#!/usr/bin/env python3
"""Build the Mini Pupper 4Q (``sku4q``) model files from the robot's STEP assembly.

The 4Q is the SKU1's legs, MD-300-150 servo modules, joints, knee tendons and servo signs on a 2.9 mm longer body
holding the Arduino UNO Q and its expansion board, with the yellow head and display. This tool finds where the STEP
puts the four servo modules (each registered against the SKU1 model's module mesh), takes the hip axes from them, and
writes the 4Q's files in ``src/mp4_sim/robot/assets/sku_4q/`` from the SKU1's:

- ``pupper.xml``: the SKU1's, with the hips moved to the 4Q's front-to-rear spacing, the 4Q body's collision box, and
  the 4Q's body, covers, end plates, UNO Q, expansion board, head and screen as the visual meshes (``parts/base_*``);
- ``scene.xml``, ``servo_map.json`` and the leg meshes: the SKU1's (the same legs);
- ``parts/base_screen_face.obj`` and ``parts/screen_face.png``: the face shown on the screen (``--face``);
- ``urdf/sku_4q.urdf`` and ``meshes/``: the SKU1's URDF with the 4Q's hips and body (``base_link.STL``), and the
  inertials of the model with the 4Q's weighed masses (``--masses``; without it, the SKU1 URDF's CAD inertials);
- ``SHA256SUMS``, and ``cad/sku_4q/build_report.json``: what was measured (the hip spacing, the fit residuals, the body
  box, the display's collision box) for ``mp4_sim.robots``.

The media carrier board and the camera on its mount are not part of the model (``EXCLUDED``): the 4Q is modelled bare,
like the SKU1 without its lidar.

    pip install cadquery-ocp trimesh fast-simplification scipy        # besides mp4_sim's own requirements
    python cad/sku_4q/build_sku4q.py --step path/to/assembly.STEP --face path/to/face.png \\
        [--masses src/mp4_sim/robot/assets/sku_4q/measured/sku4q_masses_424g.json]

Run from the repository root. The output is deterministic for one STEP file and one set of library versions.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import shutil
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "src" / "mp4_sim" / "robot" / "assets"
SKU1 = ASSETS / "sku_1"
OUT = ASSETS / "sku_4q"
REPORT = Path(__file__).resolve().parent / "build_report.json"
LEGS = ("FR", "FL", "RR", "RL")
SKU1_HIP_X = 0.048538            # pupper.xml: the SKU1's hips, m forward / back of the base origin
SKU1_HIP_Y, SKU1_HIP_Z = 0.0315, -0.000640071

# STEP part names (the assembly's, Chinese where the CAD has them) -> role
ROLES = (
    ("new servo", "module"), ("base2.0", "chassis"), ("上盖", "top_cover"), ("下盖", "bottom_cover"),
    ("bar", "end_plate"), ("display", "display"), ("屏幕", "screen"), ("UNO Q simplified", "unoq"),
    ("Arduino_UNO_Q_EXT", "expansion"),
    ("ASX00083", "media_carrier"), ("底座", "camera_mount"), ("asm20", "camera"), ("1", "camera"),
    ("大腿", "leg"), ("小腿", "leg"), ("连杆", "leg"), ("舵机臂", "leg"), ("轴承", "leg"),
)
EXCLUDED = ("media_carrier", "camera_mount", "camera")      # optional accessories, not modelled
# the 4Q's visual meshes: file stem -> (roles, material)
BODY_MESHES = {
    "base_body": (("chassis",), "body"),
    "base_top_cover": (("top_cover",), "top_cover"),
    "base_bottom_cover": (("bottom_cover",), "bottom_cover"),
    "base_frame": (("end_plate",), "frame"),
    "base_display": (("display",), "display_frame"),
    "base_screen": (("screen",), "screen"),
}
BOARD_MESHES = {"unoq": ("base_unoq_pcb", "base_unoq_parts"), "expansion": ("base_expansion_pcb", "base_expansion_parts")}
BOARD_FACES = {"expansion": 12000}           # decimate a board's components to about this many faces


# ---------------------------------------------------------------- STEP

def _decode(s: str) -> str:
    return re.sub(r"\\X2\\([0-9A-Fa-f]+)\\X0\\", lambda m: "".join(chr(int(m.group(1)[i:i + 4], 16))
                                                             for i in range(0, len(m.group(1)), 4)), s)


def read_step(path: Path, deflection_mm: float = 0.1) -> list:
    """Every leaf part instance of the assembly: (name, vertices (n, 3) mm, faces (m, 3)), in the STEP's frame."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.OCP.collections import Sequence_TDF_Label
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
    import trimesh

    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    if r.ReadFile(str(path)) != 1:
        raise SystemExit(f"cannot read {path}")
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name_of(lab):
        a = TDataStd_Name()
        return _decode(a.Get().ToExtString()) if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else ""

    parts = []

    def walk(lab, loc):
        if XCAFDoc_ShapeTool.IsReference_s(lab):
            ref = TDF_Label()
            XCAFDoc_ShapeTool.GetReferredShape_s(lab, ref)
            walk(ref, loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(lab)))
            return
        if XCAFDoc_ShapeTool.IsAssembly_s(lab):
            comps = Sequence_TDF_Label()
            XCAFDoc_ShapeTool.GetComponents_s(lab, comps, False)
            for i in range(1, comps.Length() + 1):
                walk(comps.Value(i), loc)
            return
        shape = XCAFDoc_ShapeTool.GetShape_s(lab)
        BRepMesh_IncrementalMesh(shape, deflection_mm, False, 0.5, True)
        vs, fs, off = [], [], 0
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        while exp.More():
            face = TopoDS.Face(exp.Current())
            fl = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, fl)
            if tri is not None:
                tr = fl.Transformation()
                p = np.array([(q.X(), q.Y(), q.Z()) for q in (tri.Node(k).Transformed(tr) for k in range(1, tri.NbNodes() + 1))])
                t = np.array([tri.Triangle(k).Get() for k in range(1, tri.NbTriangles() + 1)]) - 1
                if face.Orientation() == TopAbs_REVERSED:
                    t = t[:, ::-1]
                vs.append(p)
                fs.append(t + off)
                off += len(p)
            exp.Next()
        if vs:
            tr = loc.Transformation()
            M = np.array([[tr.Value(i, j) for j in range(1, 5)] for i in range(1, 4)])
            V = np.vstack(vs) @ M[:, :3].T + M[:, 3]
            mesh = trimesh.Trimesh(V, np.vstack(fs), process=False)
            mesh.merge_vertices(digits_vertex=6)
            parts.append((name_of(lab), np.asarray(mesh.vertices), np.asarray(mesh.faces)))

    labels = Sequence_TDF_Label()
    st.GetFreeShapes(labels)
    for i in range(1, labels.Length() + 1):
        walk(labels.Value(i), TopLoc_Location())
    return parts


def role(name: str) -> str | None:
    for key, r in ROLES:
        if name == key or (len(key) > 1 and key in name):
            return r
    return None


# ---------------------------------------------------------------- the SKU1's modules, and the fit

def sku1_modules() -> dict:
    """The SKU1 model's servo-module mesh per leg (vertices mm, faces) in its base frame at its stand, and its hip
    axis point (mm)."""
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(SKU1 / "pupper.xml"))
    d = mujoco.MjData(m)
    c = json.loads((SKU1 / "measured" / "sku1_contract.json").read_text())
    for n, v in zip(c["joint_order"], c["stand_joint_rad"]):
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
    d.qpos[3] = 1.0
    mujoco.mj_forward(m, d)
    base = d.xpos[m.body("base").id]
    out = {}
    for leg in LEGS:
        mid = m.mesh(f"{leg}_hip_motor").id
        g = next(i for i in range(m.ngeom) if m.geom_dataid[i] == mid and m.geom_group[i] == 1)
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(float)
        f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
        Rg = np.zeros(9)
        mujoco.mju_quat2Mat(Rg, m.geom_quat[g])
        v = v @ Rg.reshape(3, 3).T + m.geom_pos[g]
        b = m.geom_bodyid[g]
        v = v @ d.xmat[b].reshape(3, 3).T + d.xpos[b] - base
        out[leg] = (v * 1000.0, f, (d.xpos[m.body(f"{leg}_hip").id] - base) * 1000.0)
    return out


def _icp(src, dst, R, t, iters=80):
    from scipy.spatial import cKDTree
    tree = cKDTree(dst)
    for _ in range(iters):
        p = src @ R.T + t
        dd, idx = tree.query(p)
        keep = dd < np.percentile(dd, 90)
        P, Q = p[keep], dst[idx[keep]]
        mp, mq = P.mean(0), Q.mean(0)
        U, _, Vt = np.linalg.svd((P - mp).T @ (Q - mq))
        D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
        dR = Vt.T @ D @ U.T
        R, t = dR @ R, dR @ (t - mp) + mq
    dd, _ = tree.query(src @ R.T + t)
    return R, t, float(np.sqrt(np.mean(dd ** 2)))


def _cyl_axis(V, F):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    n = np.cross(b - a, c - a)
    ar = np.linalg.norm(n, axis=1)
    n = n / np.maximum(ar, 1e-12)[:, None]
    w, E = np.linalg.eigh((n * ar[:, None]).T @ n)
    k = int(np.argmax([abs(w[i] - np.mean(np.delete(w, i))) for i in range(3)]))
    return E[:, k]


def fit_base_frame(parts: list) -> dict:
    """The 4Q's base frame in the STEP's (R: base -> STEP rotation, O: origin, mm) and its hips' x, from its four
    servo modules registered against the SKU1's."""
    import trimesh
    mods = [(V, F) for n, V, F in parts if role(n) == "module"]
    if len(mods) != 4:
        raise SystemExit(f"expected 4 servo modules, found {len(mods)}")
    cents = np.array([V.mean(0) for V, _ in mods])
    lat = np.array([_cyl_axis(V, F) for V, F in mods])
    lat = np.array([a if a @ lat[0] > 0 else -a for a in lat]).mean(0)
    lat /= np.linalg.norm(lat)
    head = np.vstack([V for n, V, F in parts if role(n) in ("display", "screen")]).mean(0)
    fwd = head - cents.mean(0)
    fwd -= (fwd @ lat) * lat
    fwd /= np.linalg.norm(fwd)
    up = np.cross(fwd, lat)
    shins = np.vstack([V for n, V, F in parts if "小腿" in n]).mean(0)
    if (shins - cents.mean(0)) @ up > 0:            # the feet are below: y = left so that z = x * y points up
        lat, up = -lat, -up
    R0 = np.c_[fwd, lat, up]
    ref = sku1_modules()
    fits = {}
    for V, F in mods:
        b = R0.T @ (V.mean(0) - cents.mean(0))
        leg = ("F" if b[0] > 0 else "R") + ("L" if b[1] > 0 else "R")
        src_v, src_f, hip = ref[leg]
        rng = np.random.default_rng(0)
        dst = trimesh.Trimesh(V, F, process=False).sample(20000, seed=rng)
        src = trimesh.Trimesh(src_v, src_f, process=False).sample(8000, seed=np.random.default_rng(1))
        R, t, rms = _icp(src, dst, R0, V.mean(0) - R0 @ src_v.mean(0))
        fits[leg] = {"R": R, "t": t, "rms_mm": rms, "hip": hip}
    if sorted(fits) != sorted(LEGS):
        raise SystemExit(f"the modules did not sort into four legs: {sorted(fits)}")
    # each leg's hip axis, mapped from the SKU1's into the STEP
    q = {leg: f["R"] @ f["hip"] + f["t"] for leg, f in fits.items()}
    x = np.mean([f["R"][:, 0] for f in fits.values()], axis=0)
    x /= np.linalg.norm(x)
    y = (q["FL"] + q["RL"]) - (q["FR"] + q["RR"])
    y -= (y @ x) * x
    y /= np.linalg.norm(y)
    R = np.c_[x, y, np.cross(x, y)]
    hx = 0.5 * float(((q["FL"] + q["FR"]) / 2 - (q["RL"] + q["RR"]) / 2) @ x)          # mm
    nominal = {leg: np.array([hx if leg[0] == "F" else -hx, SKU1_HIP_Y * 1000 * (1 if leg[1] == "L" else -1),
                              SKU1_HIP_Z * 1000]) for leg in LEGS}
    O = np.mean([q[leg] - R @ nominal[leg] for leg in LEGS], axis=0)
    resid = {leg: float(np.linalg.norm(R.T @ (q[leg] - O) - nominal[leg])) for leg in LEGS}
    return {"R": R, "O": O, "hip_x_m": round(hx / 1000.0, 6), "module_fit_rms_mm": {k: round(f["rms_mm"], 3) for k, f
            in fits.items()}, "hip_axis_residual_mm": {k: round(v, 3) for k, v in resid.items()}}


# ---------------------------------------------------------------- meshes

def to_base(V, frame):
    return (V - frame["O"]) @ frame["R"] / 1000.0          # mm STEP -> m base


def split_board(V, F):
    """A board's mesh in two: its circuit board (the connected piece with the largest outline) and the rest."""
    import trimesh
    mesh = trimesh.Trimesh(V, F, process=False)
    pieces = mesh.split(only_watertight=False)
    ext = [np.sort(p.extents)[1] * np.sort(p.extents)[2] for p in pieces]
    k = int(np.argmax(ext))
    rest = [p for i, p in enumerate(pieces) if i != k]
    return pieces[k], (trimesh.util.concatenate(rest) if rest else None)


def decimate(mesh, faces):
    import fast_simplification
    import trimesh
    if mesh is None or len(mesh.faces) <= faces:
        return mesh
    v, f = fast_simplification.simplify(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.int32),
                                        target_reduction=1.0 - faces / len(mesh.faces))
    return trimesh.Trimesh(v, f, process=False)


def write_stl(mesh, path: Path) -> None:
    mesh.export(path, file_type="stl")


def screen_face_quad(screen_V, screen_F, frame, out_obj: Path) -> None:
    """The face quad 0.2 mm in front of the screen's front face, its largest forward-facing plane (texture u towards
    the robot's left, v up the screen)."""
    import trimesh
    mesh = trimesh.Trimesh(to_base(screen_V, frame), screen_F, process=False)
    best = None
    for facet, n in zip(mesh.facets, mesh.facets_normal):
        area = float(mesh.area_faces[facet].sum())
        if n[0] > 0.3 and (best is None or area > best[0]):
            best = (area, facet, n)
    if best is None:
        raise SystemExit("the screen has no forward-facing face")
    _, facet, n = best
    pts = mesh.vertices[np.unique(mesh.faces[facet])]
    c = pts.mean(0)
    yv = np.array([0.0, 1.0, 0.0]) - n[1] * n
    yv /= np.linalg.norm(yv)
    uv = np.cross(n, yv)
    uv = uv if uv[2] > 0 else -uv
    a, b = (pts - c) @ yv, (pts - c) @ uv
    c = c + 0.0002 * n
    corners = [c + yv * a.min() + uv * b.min(), c + yv * a.max() + uv * b.min(),
               c + yv * a.max() + uv * b.max(), c + yv * a.min() + uv * b.max()]
    lines = ["# generated by cad/sku_4q/build_sku4q.py: screen face quad"]
    lines += ["v %.7g %.7g %.7g" % tuple(p) for p in corners]
    lines += ["vt 0 0", "vt 1 0", "vt 1 1", "vt 0 1", "f 1/1 2/2 3/3", "f 1/1 3/3 4/4"]
    out_obj.write_text("\n".join(lines) + "\n", newline="\n")


def display_box(V) -> tuple:
    """The smallest box about the head (display frame and screen) turned about the base's y axis, 0.5 deg steps:
    (centre (m), pitch (deg), half sizes (m))."""
    best = None
    for pitch in np.arange(0.0, 90.0, 0.5):
        a = np.radians(pitch)
        Ry = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
        P = V @ Ry                                   # the box's frame: rows are base -> box
        lo, hi = P.min(0), P.max(0)
        vol = np.prod(hi - lo)
        if best is None or vol < best[0]:
            best = (vol, pitch, Ry @ ((lo + hi) / 2), (hi - lo) / 2)
    _, pitch, c, h = best
    return tuple(round(float(v), 5) for v in c), float(pitch), tuple(round(float(v) + 0.00001, 5) for v in h)


# ---------------------------------------------------------------- the model files

def write_pupper_xml(frame: dict, box: dict, materials_extra: str) -> str:
    x = (SKU1 / "pupper.xml").read_text().replace("\r\n", "\n")
    x = x.replace("<!-- GENERATED by build_model.py - edit that, not this file. -->",
                  "<!-- GENERATED by cad/sku_4q/build_sku4q.py from sku_1/pupper.xml and the 4Q's STEP: the SKU1's legs\n"
                  "     on the 4Q's body. Edit the tool, not this file. -->", 1)
    old, new = f"{SKU1_HIP_X:.6f}", f"{frame['hip_x_m']:.6f}"
    n = x.count(f'pos="{old} ') + x.count(f'pos="-{old} ')
    if n != 8:                                       # 4 hips, 4 ghost hips
        raise SystemExit(f"expected 8 hip positions in sku_1/pupper.xml, found {n}")
    x = x.replace(f'pos="{old} ', f'pos="{new} ').replace(f'pos="-{old} ', f'pos="-{new} ')
    # the base's visual meshes and collision box
    a = x.index('      <geom class="visual" mesh="base_body"')
    b = x.index('      <site name="imu"')
    geoms = [f'      <geom class="visual" mesh="{stem}" material="{mat}"/>'
             for stem, (_, mat) in BODY_MESHES.items() if stem not in ("base_display", "base_screen")]
    geoms += ['      <geom class="visual" mesh="base_unoq_pcb" material="unoq_pcb"/>',
              '      <geom class="visual" mesh="base_unoq_parts" material="dark"/>',
              '      <geom class="visual" mesh="base_expansion_pcb" material="expansion_pcb"/>',
              '      <geom class="visual" mesh="base_expansion_parts" material="dark"/>',
              '      <geom class="visual" mesh="base_display" material="display_frame" group="2"/>',
              '      <geom class="visual" mesh="base_screen" material="screen" group="2"/>',
              '      <geom class="visual" mesh="base_screen_face" material="face" group="2"/>',
              '      <geom class="collision" type="box" size="%.4f %.4f %.4f" pos="0 0 %.4f"/>'
              % (box["half"][0], box["half"][1], box["half"][2], box["z"])]
    x = x[:a] + "\n".join(geoms) + "\n" + x[b:]
    # the ghost body (g_base, a see-through copy for showing targets; mp4_sim.robot.model.get_spec removes it): the
    # 4Q's base meshes in place of the SKU1's, so that scene.xml opens on its own as the SKU1's does
    a = x.index('      <geom class="ghost" mesh="base_body"')
    end = '      <geom class="ghost" mesh="base_screen_face" material="ghost"/>\n'
    b = x.index(end, a) + len(end)
    ghost = [g.replace('class="visual"', 'class="ghost"').split(" material=")[0] + ' material="ghost"/>'
             for g in geoms if 'class="visual"' in g]
    x = x[:a] + "\n".join(ghost) + "\n" + x[b:]
    # the meshes
    a = x.index('    <mesh name="base_body"')
    b = x.index("  </asset>")
    stems = list(BODY_MESHES) + [s for pair in BOARD_MESHES.values() for s in pair]
    mesh_lines = [f'    <mesh name="{s}" file="{s}.stl"/>' for s in sorted(stems)]
    mesh_lines.append('    <mesh name="base_screen_face" file="base_screen_face.obj" inertia="shell"/>')
    x = x[:a] + "\n".join(sorted(mesh_lines)) + "\n" + x[b:]
    x = x.replace('    <material name="foot"', materials_extra + '    <material name="foot"', 1)
    return x


def write_urdf(frame: dict, inertials: dict | None) -> str:
    u = (SKU1 / "urdf" / "sku_1_urdf_fixed.urdf").read_text().replace("\r\n", "\n")
    u = u.replace('name="sku_1_urdf_fixed"', 'name="sku_4q"', 1)
    u = u.replace("package://sku_1_urdf_fixed/meshes/", "package://sku_4q/meshes/")
    u = u.replace("<!-- This URDF was automatically created by SolidWorks",
                  "<!-- Mini Pupper 4Q (sku4q), made by cad/sku_4q/build_sku4q.py from the SKU1's URDF: the 4Q's hips and\n"
                  "     body (base_link.STL: chassis, covers, UNO Q, expansion board, head; no media carrier or camera)"
                  + (", the inertials of the model with the 4Q's weighed masses" if inertials else "") + ".\n"
                  "     The SKU1's URDF: This URDF was automatically created by SolidWorks", 1)
    # the four hip joints' origins (the CAD export writes each x with its own last digits): x to the 4Q's hips
    hip = re.compile(r'(<joint\n    name="[a-z_]+_hip_joint"\n    type="continuous">\n    <origin\n      xyz=")(-?)0\.04853797121027\d* ')
    u, k = hip.subn(lambda m: f'{m.group(1)}{m.group(2)}{frame["hip_x_m"]!r} ', u)
    if k != 4:
        raise SystemExit(f"expected 4 hip joint origins in the SKU1's URDF, found {k}")
    if inertials:
        def sub(match):
            link = match.group(1)
            m, c, I = inertials[link]
            body = (f'  <link\n    name="{link}">\n    <inertial>\n      <origin\n        xyz="{c[0]:.9g} {c[1]:.9g} {c[2]:.9g}"\n'
                    f'        rpy="0 0 0" />\n      <mass\n        value="{m:.9g}" />\n      <inertia\n'
                    f'        ixx="{I[0, 0]:.9g}"\n        ixy="{I[0, 1]:.9g}"\n        ixz="{I[0, 2]:.9g}"\n'
                    f'        iyy="{I[1, 1]:.9g}"\n        iyz="{I[1, 2]:.9g}"\n        izz="{I[2, 2]:.9g}" />\n    </inertial>')
            return body
        u, k = re.subn(r'  <link\n    name="([a-z_]+)">\n    <inertial>.*?</inertial>', sub, u, flags=re.S)
        if k != 13:
            raise SystemExit(f"expected 13 links in the SKU1's URDF, replaced {k}")
    return u


URDF_LINKS = {"base_link": "base"}
for _leg, _name in (("FL", "front_left"), ("FR", "front_right"), ("RL", "back_left"), ("RR", "back_right")):
    URDF_LINKS[f"{_name}_hip_link"] = f"{_leg}_hip"
    URDF_LINKS[f"{_name}_leg_upper_link"] = f"{_leg}_thigh"
    URDF_LINKS[f"{_name}_leg_lower_link"] = f"{_leg}_calf"


def model_inertials(masses_json: Path) -> dict:
    """Per URDF link: (mass, centre of mass, inertia matrix about it) of the 4Q model with its weighed masses, in the
    body's frame (the URDF links' frames are the MJCF bodies')."""
    import sys
    sys.path.insert(0, str(ROOT / "src"))
    import mujoco
    from mp4_sim.robot import model as rm
    m = rm.get_spec(legs=rm.Legs(robot="sku4q"), masses_json=str(masses_json)).compile()
    out = {}
    for link, body in URDF_LINKS.items():
        b = m.body(body).id
        Rq = np.zeros(9)
        mujoco.mju_quat2Mat(Rq, m.body_iquat[b])
        Rq = Rq.reshape(3, 3)
        out[link] = (float(m.body_mass[b]), m.body_ipos[b].copy(), Rq @ np.diag(m.body_inertia[b]) @ Rq.T)
    return out


def sha256_lf(p: Path) -> str:
    b = p.read_bytes()
    if p.suffix.lower() in {".xml", ".json", ".py", ".csv", ".md", ".txt"}:
        b = b.replace(b"\r\n", b"\n")
    return hashlib.sha256(b).hexdigest()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--step", required=True, help="the 4Q's STEP assembly")
    ap.add_argument("--face", required=True, help="the face on the screen (PNG)")
    ap.add_argument("--masses", help="the 4Q's masses file: the URDF gets the weighed model's inertials")
    ap.add_argument("--deflection-mm", type=float, default=0.1, help="the STEP's tessellation (default 0.1 mm)")
    a = ap.parse_args(argv)
    import trimesh

    parts = read_step(Path(a.step), a.deflection_mm)
    roles = {}
    for n, V, F in parts:
        roles.setdefault(role(n), []).append((n, V, F))
    unknown = sorted({n for n, _, _ in roles.get(None, [])})
    if unknown:
        raise SystemExit(f"STEP parts with no role (ROLES): {unknown}")
    frame = fit_base_frame(parts)
    print("hips at x = +-%.3f mm; module fit rms %s mm; hip axis residuals %s mm"
          % (frame["hip_x_m"] * 1000, frame["module_fit_rms_mm"], frame["hip_axis_residual_mm"]))

    (OUT / "parts").mkdir(parents=True, exist_ok=True)
    (OUT / "meshes").mkdir(exist_ok=True)
    (OUT / "urdf").mkdir(exist_ok=True)
    body_all = []
    for stem, (rs, _) in BODY_MESHES.items():
        ms = [trimesh.Trimesh(to_base(V, frame), F, process=False) for r in rs for _, V, F in roles[r]]
        mesh = trimesh.util.concatenate(ms)
        write_stl(mesh, OUT / "parts" / f"{stem}.stl")
        body_all.append(mesh)
    for r, (pcb_stem, parts_stem) in BOARD_MESHES.items():
        (_, V, F), = roles[r]
        pcb, rest = split_board(to_base(V, frame), F)
        rest = decimate(rest, BOARD_FACES.get(r, 10 ** 9))
        write_stl(pcb, OUT / "parts" / f"{pcb_stem}.stl")
        write_stl(rest, OUT / "parts" / f"{parts_stem}.stl")
        body_all += [pcb, rest]
    screen_face_quad(roles["screen"][0][1], roles["screen"][0][2], frame, OUT / "parts" / "base_screen_face.obj")
    shutil.copyfile(a.face, OUT / "parts" / "screen_face.png")
    for p in sorted((SKU1 / "parts").glob("[FR][LR]_*.stl")):            # the legs: the SKU1's
        shutil.copyfile(p, OUT / "parts" / p.name)

    # the body's collision box: the chassis, covers, end plates and the UNO Q (not the head: its own optional box)
    keep = [trimesh.Trimesh(to_base(V, frame), F, process=False) for r in ("chassis", "top_cover", "bottom_cover",
            "end_plate", "unoq") for _, V, F in roles[r]]
    allv = np.vstack([k.vertices for k in keep])
    chassis = np.vstack([to_base(V, frame) for _, V, _ in roles["chassis"]])
    hx = float(np.abs(chassis[:, 0]).max()) + 0.0005             # as the SKU1's: the body's length + 0.5 mm
    hy = float(np.ceil(np.abs(allv[:, 1]).max() * 1e4) / 1e4)
    zlo, zhi = float(allv[:, 2].min()), float(allv[:, 2].max())
    box = {"half": (round(hx, 4), hy, round((zhi - zlo) / 2, 4)), "z": round((zhi + zlo) / 2, 4),
           "top_z_m": round(zhi, 4)}
    head = np.vstack([to_base(V, frame) for r in ("display", "screen") for _, V, _ in roles[r]])
    dbox = display_box(head)

    materials = ('    <material name="unoq_pcb" rgba="0 0.42 0.46 1" specular="0.12" shininess="0.25"/>\n'
                 '    <material name="expansion_pcb" rgba="0.05 0.12 0.16 1" specular="0.12" shininess="0.25"/>\n')
    (OUT / "pupper.xml").write_text(write_pupper_xml(frame, box, materials), newline="\n")
    for f in ("scene.xml", "servo_map.json"):
        (OUT / f).write_bytes((SKU1 / f).read_bytes().replace(b"\r\n", b"\n"))

    body = trimesh.util.concatenate(body_all)
    body.export(OUT / "meshes" / "base_link.STL", file_type="stl")
    for p in sorted((SKU1 / "meshes").glob("*.STL")):
        if p.name != "base_link.STL":
            shutil.copyfile(p, OUT / "meshes" / p.name)
    inertials = model_inertials(Path(a.masses)) if a.masses else None
    (OUT / "urdf" / "sku_4q.urdf").write_text(write_urdf(frame, inertials), newline="\n")

    listed = ["pupper.xml", "scene.xml", "servo_map.json"] + sorted(f"parts/{p.name}" for p in (OUT / "parts").iterdir())
    (OUT / "SHA256SUMS").write_text("".join(f"{sha256_lf(OUT / r)}  {r}\n" for r in listed), newline="\n")

    report = {"about": "cad/sku_4q/build_sku4q.py: the 4Q's geometry as measured in its STEP",
              "step": Path(a.step).name, "excluded": sorted({n for r in EXCLUDED for n, _, _ in roles.get(r, [])}),
              "hip_x_m": frame["hip_x_m"], "sku1_hip_x_m": SKU1_HIP_X,
              "thigh_axes_front_to_rear_mm": round(2 * frame["hip_x_m"] * 1000, 2),
              "module_fit_rms_mm": frame["module_fit_rms_mm"], "hip_axis_residual_mm": frame["hip_axis_residual_mm"],
              "base_box": box, "display_box": {"centre_m": dbox[0], "pitch_deg": dbox[1], "half_m": dbox[2]},
              "base_R_step": np.round(frame["R"], 6).tolist(), "base_origin_step_mm": np.round(frame["O"], 3).tolist()}
    REPORT.write_text(json.dumps(report, indent=1) + "\n", newline="\n")
    print(json.dumps({k: report[k] for k in ("thigh_axes_front_to_rear_mm", "base_box", "display_box")}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
