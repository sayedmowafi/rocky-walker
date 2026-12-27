"""Pack the CAD meshes and dance moves for the 3D website.

    uv run --with trimesh python web/export_assets.py

Writes web/public/rocky.glb (one mesh per robot segment and colour group, metres, each in its
joint's frame), web/public/moves.json (body pose + 15 joint angles per frame, from the real move
player), web/public/spec.json (geometry and cover masses) and web/tests/walk.json (a reference
walk the browser's controller is tested against).
"""

from __future__ import annotations

import json
import tomllib
from pathlib import Path

import numpy as np
import trimesh

from rocky.commands import BodyVelocity
from rocky.config import DEFAULT_CONFIG_PATH, load_config
from rocky.showcase.animation import CLIPS, walk_frames

WEB = Path(__file__).resolve().parent
MESHES = WEB.parent / "cad" / "meshes"
PETG = 1.27e-3  # g/mm3
KIT_CONTENTS_G = 100.0  # allowance: bandage, gauze, plasters, wipes, gloves, small scissors
ORIGIN_X = {"coxa": 0.0, "femur": 40.0, "tibia": 110.0}
COVER_GROUP = {
    "HipMotorCover": "hip",
    "HipWireRoof": "hip",
    "HipFill": "hip",
    "HipSideCap": "hip",
    "ThighRoofAndKnee": "thigh",
    "KneeMotorCover": "thigh",
    "ThighWireRail": "thigh",
    "KneeSideCap": "knee",
    "KneeSideCapIdler": "knee",
    "ShinFairing": "shin",
}


def slot(name: str, color: str) -> str:
    if "CarapaceCap" in name:
        return "cap"
    if name.startswith("Carapace__"):
        return "shell"
    if any(k in name for k in ("switch", "port", "camera")):
        return "servos"  # dark parts you can see from outside
    if name.startswith("Electronics__"):
        return "electronics"
    if name.startswith("Chassis__"):
        return "chassis"
    if "FootCap" in name:
        return "feet"
    return {"grey": "servos", "silver": "metal"}.get(color, "legs")


def main() -> None:
    groups: dict[str, list[trimesh.Trimesh]] = {}
    manifest = json.loads((MESHES / "manifest.json").read_text())
    for part in manifest["parts"]:
        mesh = trimesh.load_mesh(MESHES / part["file"])
        mesh.apply_translation(-np.array(part["origin_mm"], float))
        groups.setdefault(f"{part['segment']}__{slot(part['file'], part['color'])}", []).append(
            mesh
        )

    grams: dict[str, float] = {}
    for path in sorted((WEB / "covers").glob("*.stl")):
        comp, name = path.stem.split("__")
        kind, name = name.split("_", 1)
        seg = comp.lower()
        mesh = trimesh.load_mesh(path)
        mesh.apply_translation([-ORIGIN_X[seg], 0, 0])
        if kind == "CABLE":
            key = "cables"
        else:
            group = COVER_GROUP[name]
            key = f"cover_{group}"
            grams[group] = grams.get(group, 0.0) + abs(mesh.volume) * PETG
        groups.setdefault(f"{seg}__{key}", []).append(mesh)

    kit_g = KIT_CONTENTS_G - abs(groups["torso__cap"][0].volume) * PETG  # it replaces the cap
    hinge = json.loads((WEB / "kit" / "kit.json").read_text())["hinge_mm"]
    for path in sorted((WEB / "kit").glob("*.stl")):
        mesh = trimesh.load_mesh(path)
        name = path.stem
        if name in ("kit_base", "kit_lid", "kit_cross"):
            kit_g += abs(mesh.volume) * PETG
        if name in ("kit_lid", "kit_cross"):
            mesh.apply_translation(-np.array(hinge))
        groups[f"torso__{name}"] = [mesh]

    scene = trimesh.Scene()
    for name, meshes in groups.items():
        mesh = trimesh.util.concatenate(meshes)
        mesh.apply_scale(0.001)
        mesh.visual = trimesh.visual.ColorVisuals()
        scene.add_geometry(mesh, node_name=name, geom_name=name)
    (WEB / "public" / "rocky.glb").write_bytes(scene.export(file_type="glb", include_normals=False))

    cfg = load_config()
    moves = {}
    for name in ("dance", "ring-ripple", "star-step", "rock-mode", "rest-mode"):
        moves[name] = [
            [round(float(v), 5) for v in (*f.pose_world[:3].reshape(-1), *f.angles.reshape(-1))]
            for f in CLIPS[name](cfg)
        ]
    (WEB / "public" / "moves.json").write_text(json.dumps(moves, separators=(",", ":")))

    raw = tomllib.loads(DEFAULT_CONFIG_PATH.read_text(encoding="utf-8"))
    spec = {k: raw[k] for k in ("body", "leg", "limits", "gait", "motion")}
    spec["max_speed_dps"] = raw["servo"]["max_speed_dps"]
    spec["total_kg"] = raw["mass"]["total_kg"]
    spec["cover_grams_per_leg"] = {k: round(v, 1) for k, v in grams.items()}
    spec["kit_grams"] = round(kit_g)
    spec["kit_hinge_mm"] = hinge
    (WEB / "public" / "spec.json").write_text(json.dumps(spec, indent=1) + "\n")

    ref = {}
    for gait in ("wave", "star"):
        frames = walk_frames(
            cfg,
            lambda t: BodyVelocity(0.03, 0.02, 0.1) if t < 5 else BodyVelocity(),
            8.0,
            gait=gait,
        )
        ref[gait] = [f.angles.reshape(-1).round(6).tolist() for f in frames]
    (WEB / "tests" / "walk.json").write_text(json.dumps(ref, separators=(",", ":")))
    print({n: len(g) for n, g in groups.items()}, spec["cover_grams_per_leg"])


if __name__ == "__main__":
    main()
