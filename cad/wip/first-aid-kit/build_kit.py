r"""First aid box concept: a five-cornered box that replaces the shell's centre cap.

    PYTHONPATH=. uv run --with trimesh --with manifold3d --with scipy --with networkx \
        --with rtree python cad/wip/first-aid-kit/build_kit.py

Robot coordinates in mm (z = 0 at the hip axis). Writes web/kit/ and prints the fit checks.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import trimesh
from trimesh.creation import box, cylinder

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "web" / "kit"
PETG = 1.27e-3  # g/mm3
WALL, FLOOR = 2.0, 1.6
ROOF, LEDGE = 45.0, 42.6  # top of the shell, ledge the cap sits on
SPLIT, TOP = 68.0, 88.0  # lid line, lid top
# Outline at the roof: passes between the two microphone holes, stops short of the speaker slits.
OUTLINE = np.array([(14, -42), (62, -4), (54, 44), (24, 72)], float)
OUTLINE = np.vstack([OUTLINE, OUTLINE[::-1] * (-1, 1)])
LID_IN, TOP_IN = 1.5, 11.0  # how far the walls lean in at the lid line and lid top
HINGE = np.array([0.0, 72.0 - LID_IN + 3.2, SPLIT])
LATCH = (0.0, -32.0)  # magnet pair that keeps the lid shut
uni, cut = trimesh.boolean.union, trimesh.boolean.difference


def inset(d: float) -> np.ndarray:
    """The outline moved inwards by d (outwards if negative)."""
    e = np.roll(OUTLINE, -1, 0) - OUTLINE
    n = np.stack([e[:, 1], -e[:, 0]], 1) / np.linalg.norm(e, axis=1)[:, None]
    c = (n * OUTLINE).sum(1) - d
    return np.array([np.linalg.solve([n[i - 1], n[i]], [c[i - 1], c[i]]) for i in range(len(n))])


def loft(*rings: tuple[float, float]) -> trimesh.Trimesh:
    return trimesh.convex.convex_hull(np.array([(*p, z) for d, z in rings for p in inset(d)]))


def pent(r: float, z0: float, z1: float) -> trimesh.Trimesh:
    a = np.radians(72.0 * np.arange(5))
    pts = [(r * np.cos(t), r * np.sin(t), z) for z in (z0, z1) for t in a]
    return trimesh.convex.convex_hull(np.array(pts))


def at(mesh: trimesh.Trimesh, x: float, y: float, z: float) -> trimesh.Trimesh:
    return mesh.apply_translation((x, y, z))


def rod(r: float, length: float, x: float, y: float, z: float) -> trimesh.Trimesh:
    m = cylinder(r, length, sections=48)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, (0, 1, 0)))
    return at(m, x, y, z)


def post(r: float, x: float, y: float, z0: float, z1: float) -> trimesh.Trimesh:
    return at(cylinder(r, z1 - z0, sections=40), x, y, (z0 + z1) / 2)


def polar(r: float, deg: float) -> tuple[float, float]:
    return r * np.cos(np.radians(deg)), r * np.sin(np.radians(deg))


def build() -> dict[str, trimesh.Trimesh]:
    meshes = ROOT / "cad" / "meshes"
    wedges = [trimesh.load_mesh(meshes / f"Carapace__Carapace_{i}.stl") for i in range(1, 6)]
    roof = trimesh.util.concatenate(wedges).convex_hull  # the shell's outside is convex
    roof.apply_translation((0, 0, 0.15))

    base = cut([loft((0, ROOF - 14), (0, ROOF), (LID_IN, SPLIT)), roof])  # follows the facets
    plug = uni([pent(31.7, LEDGE, ROOF + 1), pent(20.6, LEDGE - 2.4, LEDGE + 1)])
    base = uni([base, plug])
    base = cut([base, loft((WALL, ROOF + FLOOR), (WALL + LID_IN, SPLIT + 0.1))])
    base = uni([base, post(4.6, *LATCH, ROOF + 0.5, SPLIT)])
    base = cut([base, post(3.05, *LATCH, SPLIT - 2.2, SPLIT + 1)])
    for i in range(5):
        base = cut([base, post(3.05, *polar(27, 72 * i), LEDGE - 0.1, LEDGE + 2.1)])  # cap magnets
        for s in (-18, 18):  # the shell's own ring screws, now through the box floor
            base = cut([base, post(1.6, *polar(22.5, 72 * i + s), LEDGE - 4, ROOF + 4)])

    lid = loft((LID_IN, SPLIT + 0.3), (LID_IN + 1, SPLIT + 6), (TOP_IN, TOP))
    w = WALL
    lid = cut([lid, loft((LID_IN + w, SPLIT), (LID_IN + 1 + w, SPLIT + 6), (TOP_IN + w, TOP - w))])
    d = LID_IN + w + 0.4
    lip = cut(
        [loft((d, SPLIT - 2.2), (d, SPLIT + 3)), loft((d + 1.6, SPLIT - 3), (d + 1.6, SPLIT + 4))]
    )
    lip = cut([lip, at(box((90, 24, 20)), 0, HINGE[1] - 10, SPLIT)])  # room to swing
    boss = trimesh.boolean.intersection(
        [post(4.6, *LATCH, SPLIT + 0.3, TOP), loft((LID_IN + 1, SPLIT), (TOP_IN, TOP))]
    )
    lid = uni([lid, lip, boss, at(box((20, 7, 2.4)), 0, -42 + LID_IN - 0.5, SPLIT + 1.5)])
    lid = cut([lid, post(3.05, *LATCH, SPLIT, SPLIT + 2.5)])

    for x in (-14.0, 0.0, 14.0):
        sgn = 1 if x == 0 else -1
        k = uni(
            [
                rod(2.9, 13.6, x, *HINGE[1:]),
                at(box((13.6, 5, 5)), x, HINGE[1] - 2.5, SPLIT + sgn * 2.8),
            ]
        )
        gap = rod(3.3, 14.4, x, *HINGE[1:])
        if x == 0:
            base, lid = cut([base, gap]), uni([lid, k])
        else:
            base, lid = uni([base, k]), cut([lid, gap])
    pin = rod(1.6, 70, *HINGE)
    base, lid = cut([base, pin]), cut([lid, pin])

    cy = 14.0
    cross = uni([at(box(s), 0, cy, TOP + 0.4) for s in ((50, 16, 1.2), (16, 50, 1.2))])
    lid = cut([lid, cross])

    z = ROOF + FLOOR + 0.1
    fill = {
        "white": [
            rod(13, 52, 0, 51, z + 13),  # bandage roll
            at(box((48, 48, 11)), -13, 8, z + 18.1),  # gauze pads
        ],
        "blue": [
            at(box((76, 48, 12)), 0, 9, z + 6),  # folded gloves
            at(box((40, 20, 3)), -13, -4, z + 25.4),  # wipes
        ],
        "plaster": [at(box((58, 19, 0.9)), -8, 21, z + 24.4 + k) for k in range(8)],
        "metal": [
            at(box((6, 40, 2)), 21, 2, z + 13.4),  # small scissors
            at(box((6, 40, 2)), 28, 2, z + 13.4),
            at(trimesh.creation.annulus(4, 7, 2), 18, 26, z + 13.4),
            at(trimesh.creation.annulus(4, 7, 2), 32.5, 26, z + 13.4),
        ],
    }
    out = {"kit_base": base, "kit_lid": lid, "kit_cross": cross}
    return out | {f"kit_{k}": trimesh.util.concatenate(v) for k, v in fill.items()}


def overlap(a: trimesh.Trimesh, b: trimesh.Trimesh) -> float:
    return abs(trimesh.boolean.intersection([a, b]).volume)


def main() -> None:
    parts = build()
    OUT.mkdir(exist_ok=True)
    for name, m in parts.items():
        m.export(OUT / f"{name}.stl")
        print(name, "closed" if m.is_volume else "OPEN", m.bounds.round(1).tolist())
    (OUT / "kit.json").write_text(json.dumps({"hinge_mm": HINGE.tolist()}) + "\n")
    base, lid = parts["kit_base"], parts["kit_lid"]
    fill = [k for k in parts if k not in ("kit_base", "kit_lid", "kit_cross")]
    printed = ("kit_base", "kit_lid", "kit_cross")
    print("printed g", [round(float(abs(parts[k].volume)) * PETG, 1) for k in printed])
    room = loft((WALL, ROOF + FLOOR), (WALL + LID_IN, SPLIT)).volume
    print("room below the lid line, ml", round(room / 1000))
    meshes = ROOT / "cad" / "meshes"
    for f in sorted(meshes.glob("Carapace__*.stl")) + sorted(meshes.glob("Electronics__*.stl")):
        v = 0.0 if "CarapaceCap" in f.name else overlap(base, trimesh.load_mesh(f))
        if v > 0.05:
            print("CLASH", f.name, round(v, 2), "mm3")
    for deg in (0, 5, 15, 30, 60, 90, 110):
        t = trimesh.transformations.rotation_matrix(-np.radians(deg), (1, 0, 0), HINGE)
        m = lid.copy().apply_transform(t)
        print("lid", deg, "hits", {k: round(overlap(m, parts[k]), 1) for k in ("kit_base", *fill)})
    print("contents hit box", {k: round(overlap(parts[k], base), 1) for k in fill})
    both = trimesh.util.concatenate([base, lid])
    for name, x, y, rad in (
        ("mic", -36, -31.5, 1.2),
        ("mic", 36, -31.5, 1.2),
        ("spk", -21, -65, 14),
    ):
        keep = post(rad, x, y, ROOF, 105)
        gap = -trimesh.proximity.signed_distance(both, keep.sample(600)).max()
        print(name, "clear by about", round(float(gap), 1), "mm")


if __name__ == "__main__":
    main()
