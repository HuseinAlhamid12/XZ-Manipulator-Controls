# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "cascadio>=0.0.16",
#   "trimesh>=4.4",
#   "numpy>=2.0",
# ]
# ///
"""Convert the Siemens NX AP242 STEP assembly (Hardware/CAD/FullAsm.stpx) into kinematic GLBs.

Outputs 6 compact, color-preserving .glb sub-assemblies in Hardware/CAD/glb/ for Rerun 3D replay:
  1. static_column.glb  - 40x40 column, Z linear rail, top plate + KFL08 bearing, Z stepper + AS5600
  2. z_leadscrew.glb    - T8x8 leadscrew, flexible coupler, Z magnet (pivot-centered on screw axis)
  3. z_boom.glb         - Z linear carriage, ZGantry, brass nut, X stepper + AS5600, 20x20 + MGN12 rail
  4. x_saddle.glb       - MGN12C carriage, X-Carriage plate, belt tabs, R-axis NEMA-11 stepper + collar
  5. r_motor_gear.glb   - 20T gold pinion spur gear (pivot-centered on R-stepper bore)
  6. r_nozzle_gear.glb  - 20T gold output gear + hexagonal gripper shaft (pivot-centered on nozzle bore)
"""

from __future__ import annotations

import argparse
import math
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import cascadio
import numpy as np
import trimesh

# Exact kinematic pivots in FullAsm.stpx world meters (extracted from STEP geometry)
PIVOT_LEADSCREW = np.array([0.061, 0.0, 0.0], dtype=np.float64)
PIVOT_R_MOTOR = np.array([0.13172, 0.11938, 0.003], dtype=np.float64)
PIVOT_R_NOZZLE = np.array([0.15140, 0.09670, 0.003], dtype=np.float64)

STATIC_NAMES = {
    "4040 T-Slot extrusion with holes in corner LE-8-4040W",
    "6709K302_15 mm Wide x 280 mm Long Guide Rail for Ball Bearing Carriage",
    "ZaxisTopMount",
    "Z-Rod-Bearing",
    "Z-StepperMount",
    "6627T92_Stepper Motor",
    "Encoder-Housing-z",
}
LEADSCREW_NAMES = {
    "97783A180_Fast-Travel Ultra-Precision Lead Screw",
    "2764K135_Servomotor Precision Flexible Shaft Coupling",
}
Z_BOOM_NAMES = {
    "6709K12_Ball Bearing Carriage",
    "ZGantry",
    "T8 Screw nut",
    "X-StepperMount",
    "6627T91_Stepper Motor",
    "Encoder-Housing-x",
    "Angle Bracket 2020 Aluminium Profile Joiner",
    "20x20_aluminium_vslot_extrusion",
    "MGN12 LINEAR GUIDE RAIL, CONFIGURABLE, 300 mm_1",
}
X_SADDLE_NAMES = {
    "mgn12c",
    "X-Carriage",
    "tabs",
}
COARSE_FILES = {
    "6709K12_Ball Bearing Carriage.stp",
    "97783A180_Fast-Travel Ultra-Precision Lead Screw.stp",
    "6627T91_Stepper Motor.stp",
    "6627T92_Stepper Motor.stp",
    "2764K135_Servomotor Precision Flexible Shaft Coupling.stp",
    "AS5600_magnetic_encoder.stp",
}


def _strip_ns(tag: str) -> str:
    return tag.split("}", 1)[-1] if "}" in tag else tag


def parse_stpx_instances(stpx_path: Path) -> list[tuple[str, str, np.ndarray]]:
    """Parse Siemens NX AP242 XML assembly into (part_name, stp_filename, 4x4_world_meters)."""
    root = ET.parse(stpx_path).getroot()
    files: dict[str, str] = {}
    for el in root.iter():
        if _strip_ns(el.tag) == "File":
            id_el = next(c for c in el if _strip_ns(c.tag) == "Id")
            files[el.attrib["uid"]] = id_el.attrib["id"]

    view_to_part: dict[str, str] = {}
    view_to_file: dict[str, str] = {}
    view_children: dict[str, list[tuple[str, np.ndarray]]] = {}
    occ_to_view: dict[str, str] = {}
    root_view_uid: str | None = None

    for el in root.iter():
        if _strip_ns(el.tag) != "Part":
            continue
        pname = next(c for c in el if _strip_ns(c.tag) == "Id").attrib["id"]
        for pv in el.iter():
            if _strip_ns(pv.tag) != "PartView":
                continue
            pv_uid = pv.attrib["uid"]
            if pname == "FullAsm":
                root_view_uid = pv_uid
            view_to_part[pv_uid] = pname
            view_children[pv_uid] = []
            for c in pv:
                tag = _strip_ns(c.tag)
                if tag == "Occurrence":
                    occ_to_view[c.attrib["uid"]] = pv_uid
                elif tag == "DocumentAssignment":
                    ad = next(
                        (x for x in c if _strip_ns(x.tag) == "AssignedDocument"), None
                    )
                    if ad is not None:
                        view_to_file[pv_uid] = files.get(ad.attrib["uidRef"], "")
                elif tag == "ViewOccurrenceRelationship":
                    rel_occ = next(
                        x for x in c if _strip_ns(x.tag) == "Related"
                    ).attrib["uidRef"]
                    pl = next((x for x in c if _strip_ns(x.tag) == "Placement"), None)
                    mat = np.eye(4, dtype=np.float64)
                    if pl is not None:
                        ct = next(
                            (
                                x
                                for x in pl
                                if _strip_ns(x.tag) == "CartesianTransformation"
                            ),
                            None,
                        )
                        if ct is not None:
                            rm = next(
                                (x for x in ct if _strip_ns(x.tag) == "RotationMatrix"),
                                None,
                            )
                            tv = next(
                                (
                                    x
                                    for x in ct
                                    if _strip_ns(x.tag) == "TranslationVector"
                                ),
                                None,
                            )
                            if rm is not None and rm.text:
                                # AP242 BO Model XML stores 3x3 rotation column-major
                                mat[:3, :3] = (
                                    np.array([float(v) for v in rm.text.split()])
                                    .reshape(3, 3)
                                    .T
                                )
                            if tv is not None and tv.text:
                                mat[:3, 3] = (
                                    np.array([float(v) for v in tv.text.split()]) * 1e-3
                                )
                    view_children[pv_uid].append((rel_occ, mat))

    if root_view_uid is None:
        raise RuntimeError(f"Root assembly 'FullAsm' not found in {stpx_path}")

    instances: list[tuple[str, str, np.ndarray]] = []

    def walk(pv_uid: str, t_world: np.ndarray) -> None:
        fname = view_to_file.get(pv_uid)
        if fname:
            instances.append((view_to_part[pv_uid], fname, t_world.copy()))
        for rel_occ, mat in view_children.get(pv_uid, []):
            child_pv = occ_to_view.get(rel_occ)
            if child_pv:
                walk(child_pv, t_world @ mat)

    walk(root_view_uid, np.eye(4, dtype=np.float64))
    return instances


def classify_part(pname: str, t_world: np.ndarray) -> str | None:
    z_mm = float(t_world[2, 3]) * 1000.0
    if pname in STATIC_NAMES:
        return "static_column"
    if pname in LEADSCREW_NAMES:
        return "z_leadscrew"
    if pname in Z_BOOM_NAMES:
        return "z_boom"
    if pname in X_SADDLE_NAMES:
        return "x_saddle"
    if pname == "AS5600_magnetic_encoder":
        return "static_column" if z_mm < -50.0 else "z_boom"
    if pname == "magnet":
        return "z_leadscrew" if z_mm < -50.0 else "z_boom"
    return None


def _pbr_visual(
    rgba: list[int], metallic: float = 0.35, roughness: float = 0.45
) -> trimesh.visual.TextureVisuals:
    return trimesh.visual.TextureVisuals(
        material=trimesh.visual.material.PBRMaterial(
            baseColorFactor=rgba, metallicFactor=metallic, roughnessFactor=roughness
        )
    )


def make_spur_gear(
    n_teeth: int,
    pitch_r: float,
    thickness: float,
    rgba: list[int],
    phase_rad: float = 0.0,
) -> trimesh.Trimesh:
    """Create a watertight extruded spur gear centered at origin (crest center at 0.40 * da)."""
    mod = (2.0 * pitch_r) / n_teeth
    r_add = pitch_r + 0.90 * mod
    r_ded = pitch_r - 1.15 * mod
    da = 2.0 * math.pi / n_teeth
    pts: list[list[float]] = []
    for k in range(n_teeth):
        a0 = k * da + phase_rad
        for frac, rad in (
            (0.00, r_ded),
            (0.18, r_ded),
            (0.30, r_add),
            (0.50, r_add),
            (0.62, r_ded),
        ):
            ang = a0 + frac * da
            pts.append([rad * math.cos(ang), rad * math.sin(ang)])

    n = len(pts)
    z0, z1 = -0.5 * thickness, 0.5 * thickness
    verts = [[x, y, z0] for x, y in pts] + [[x, y, z1] for x, y in pts]
    verts.append([0.0, 0.0, z0])
    verts.append([0.0, 0.0, z1])
    cb, ct = 2 * n, 2 * n + 1
    faces: list[list[int]] = []
    for i in range(n):
        j = (i + 1) % n
        faces.append([cb, j, i])
        faces.append([ct, n + i, n + j])
        faces.append([i, j, n + j])
        faces.append([i, n + j, n + i])
    mesh = trimesh.Trimesh(
        vertices=np.asarray(verts, dtype=np.float64),
        faces=np.asarray(faces, dtype=np.int64),
        process=True,
    )
    mesh.visual = _pbr_visual(rgba, metallic=0.35, roughness=0.42)
    return mesh


def make_box(
    extents: list[float],
    center: list[float],
    rgba: list[int],
    metallic: float = 0.3,
    roughness: float = 0.5,
) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=extents)
    m.apply_translation(center)
    m.visual = _pbr_visual(rgba, metallic=metallic, roughness=roughness)
    return m


def make_cyl(
    radius: float,
    height: float,
    center: list[float],
    sections: int,
    rgba: list[int],
    metallic: float = 0.4,
    roughness: float = 0.4,
) -> trimesh.Trimesh:
    m = trimesh.creation.cylinder(radius=radius, height=height, sections=sections)
    m.apply_translation(center)
    m.visual = _pbr_visual(rgba, metallic=metallic, roughness=roughness)
    return m


def build_glbs(cad_dir: Path, out_dir: Path) -> list[Path]:
    stpx = cad_dir / "FullAsm.stpx"
    if not stpx.exists():
        raise FileNotFoundError(f"Missing STEP XML assembly: {stpx}")
    out_dir.mkdir(parents=True, exist_ok=True)
    instances = parse_stpx_instances(stpx)

    scenes: dict[str, trimesh.Scene] = {
        "static_column": trimesh.Scene(),
        "z_leadscrew": trimesh.Scene(),
        "z_boom": trimesh.Scene(),
        "x_saddle": trimesh.Scene(),
        "r_motor_gear": trimesh.Scene(),
        "r_nozzle_gear": trimesh.Scene(),
    }

    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        cache: dict[str, trimesh.Scene] = {}
        for idx, (pname, fname, t_world) in enumerate(instances):
            grp = classify_part(pname, t_world)
            if grp is None:
                continue
            if fname not in cache:
                tmp_glb = td_p / f"{fname}.glb"
                tol_l = 1.2 if fname in COARSE_FILES else 0.45
                tol_a = 0.85 if fname in COARSE_FILES else 0.50
                cascadio.step_to_glb(
                    str(cad_dir / fname),
                    str(tmp_glb),
                    tol_linear=tol_l,
                    tol_angular=tol_a,
                )
                cache[fname] = trimesh.load(tmp_glb)

            sc = cache[fname]
            t_use = t_world.copy()
            if grp == "z_leadscrew":
                t_use[:3, 3] -= PIVOT_LEADSCREW

            for gname, geom in sc.geometry.items():
                if not isinstance(geom, trimesh.Trimesh):
                    continue
                gcopy = geom.copy()
                nodes = [n for n in sc.graph.nodes_geometry if sc.graph[n][1] == gname]
                if nodes:
                    t_local, _ = sc.graph.get(nodes[0])
                    gcopy.apply_transform(t_use @ t_local)
                else:
                    gcopy.apply_transform(t_use)
                scenes[grp].add_geometry(gcopy, node_name=f"{idx}_{pname}_{gname}")

    # Add CAD-matched R-axis NEMA-11 stepper & gold upper collar on X-Carriage shelf
    # (NX log noted GearV2-fullAsm.prt was unloaded; holes extracted to 0.01 mm from X-Carriage.stp)
    rm_x, rm_y = float(PIVOT_R_MOTOR[0]), float(PIVOT_R_MOTOR[1])
    rn_x, rn_y = float(PIVOT_R_NOZZLE[0]), float(PIVOT_R_NOZZLE[1])
    shelf_top_z = 0.008

    scenes["x_saddle"].add_geometry(
        make_box(
            [0.0282, 0.0282, 0.0065],
            [rm_x, rm_y, shelf_top_z + 0.00325],
            [135, 142, 148, 255],
            0.5,
            0.4,
        ),
        node_name="r_stepper_bot",
    )
    scenes["x_saddle"].add_geometry(
        make_box(
            [0.0278, 0.0278, 0.019],
            [rm_x, rm_y, shelf_top_z + 0.016],
            [36, 40, 46, 255],
            0.3,
            0.6,
        ),
        node_name="r_stepper_mid",
    )
    scenes["x_saddle"].add_geometry(
        make_box(
            [0.0282, 0.0282, 0.0065],
            [rm_x, rm_y, shelf_top_z + 0.02875],
            [135, 142, 148, 255],
            0.5,
            0.4,
        ),
        node_name="r_stepper_top",
    )
    scenes["x_saddle"].add_geometry(
        make_cyl(
            0.010,
            0.0025,
            [rn_x, rn_y, shelf_top_z + 0.00125],
            24,
            [217, 148, 30, 255],
            0.45,
            0.35,
        ),
        node_name="r_collar_flange",
    )
    scenes["x_saddle"].add_geometry(
        make_cyl(
            0.0055,
            0.011,
            [rn_x, rn_y, shelf_top_z + 0.006],
            20,
            [217, 148, 30, 255],
            0.45,
            0.35,
        ),
        node_name="r_collar_neck",
    )

    # Exact meshing 20T spur gears (center distance = 30.03 mm -> pitch_r = 15.0 mm, 1:1 ratio)
    n_teeth = 20
    da = 2.0 * math.pi / n_teeth
    mesh_ang = math.atan2(rn_y - rm_y, rn_x - rm_x)
    gold = [224, 154, 24, 255]
    dark_gold = [196, 128, 16, 255]

    g_mot = make_spur_gear(n_teeth, 0.015, 0.009, gold, phase_rad=mesh_ang - 0.40 * da)
    g_mot.apply_translation([0.0, 0.0, -0.006])
    scenes["r_motor_gear"].add_geometry(g_mot, node_name="r_motor_spur")
    scenes["r_motor_gear"].add_geometry(
        make_cyl(0.0025, 0.016, [0.0, 0.0, -0.005], 16, [185, 195, 205, 255], 0.7, 0.3),
        node_name="r_motor_shaft",
    )

    g_noz = make_spur_gear(
        n_teeth, 0.015, 0.009, gold, phase_rad=(mesh_ang + math.pi) - 0.90 * da
    )
    g_noz.apply_translation([0.0, 0.0, -0.006])
    scenes["r_nozzle_gear"].add_geometry(g_noz, node_name="r_nozzle_spur")
    scenes["r_nozzle_gear"].add_geometry(
        make_cyl(0.0075, 0.028, [0.0, 0.0, -0.024], 6, dark_gold, 0.35, 0.40),
        node_name="r_hex_gripper",
    )
    scenes["r_nozzle_gear"].add_geometry(
        make_box(
            [0.0028, 0.0085, 0.024],
            [0.0072, 0.0, -0.024],
            [217, 70, 239, 255],
            0.1,
            0.5,
        ),
        node_name="r_yaw_marker",
    )

    outputs: list[Path] = []
    total_bytes = 0
    for name, sc in scenes.items():
        out_p = out_dir / f"{name}.glb"
        sc.export(out_p)
        sz = out_p.stat().st_size
        total_bytes += sz
        nf = sum(len(g.faces) for g in sc.geometry.values())
        print(f"Saved {out_p} ({sz / 1024:.1f} KiB, {nf:,} faces)")
        outputs.append(out_p)
    print(f"Total CAD GLB bundle: {total_bytes / (1024 * 1024):.2f} MiB")
    return outputs


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cad-dir", type=Path, default=Path("Hardware/CAD"))
    ap.add_argument("--out-dir", type=Path, default=Path("Hardware/CAD/glb"))
    args = ap.parse_args()
    build_glbs(args.cad_dir, args.out_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
