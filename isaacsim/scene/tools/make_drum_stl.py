"""Generate a 200 L open-head (radwaste style) steel drum as a watertight STL in millimetres.

Stand-in for a downloaded STL. Dimensions follow the reference sheet
"200L Standard Drum: D567-615 mm x H884 mm":
  shell OD 567, W-shaped rolling hoops OD 585, bolt closing ring OD 600,
  615 across the ring bolt lug, overall height 884. Lid with 2" and 3/4" bungs.
Z-up, origin at the bottom centre, bolt lug on -Y.

usage: python make_drum_stl.py OUT.stl [--sections 192]
"""
import argparse

import numpy as np
import trimesh

H = 884.0
R_BODY = 283.5     # shell, OD 567
R_CHIME = 290.0    # bottom chime, OD 580
R_HOOP = 292.5     # rolling hoops, OD 585
R_RING = 300.0     # closing ring, OD 600
Z_LID = 876.0      # lid plane (ring top is at H)
Z_RING = 852.0     # bottom edge of the closing ring


def w_hoop(zc):
    return [(R_BODY, zc - 16), (R_HOOP, zc - 10), (R_HOOP, zc - 6), (288, zc - 1),
            (288, zc + 1), (R_HOOP, zc + 6), (R_HOOP, zc + 10), (R_BODY, zc + 16)]


def profile():
    pts = [(0.0, 8), (272, 8), (278, 4), (282, 0), (287, 0), (R_CHIME, 3),
           (R_CHIME, 13), (287, 17), (R_BODY, 20)]
    pts += w_hoop(H / 3) + w_hoop(2 * H / 3)
    pts += [(R_BODY, Z_RING - 2), (290, Z_RING), (297, Z_RING + 4), (R_RING, Z_RING + 9),
            (R_RING, H - 6), (297, H - 1), (292, H), (285, H), (281, H - 4), (276, Z_LID),
            (262, Z_LID), (258, Z_LID - 3), (248, Z_LID - 3), (244, Z_LID), (0.0, Z_LID)]
    return np.array(pts, dtype=float)


def bung(ang_deg, r, d_flange, d_plug):
    x, y = r * np.cos(np.radians(ang_deg)), r * np.sin(np.radians(ang_deg))
    return [trimesh.creation.cylinder(radius=d_flange / 2, sections=48,
                                      segment=[(x, y, Z_LID - 2), (x, y, Z_LID + 3)]),
            trimesh.creation.cylinder(radius=d_plug / 2, sections=48,
                                      segment=[(x, y, Z_LID + 3), (x, y, Z_LID + 6)])]


def bolt_lug():
    lug = trimesh.creation.box(extents=[70, 22, 24])
    lug.apply_translation([0, -304, Z_RING + 18])        # outer face at y=-315 -> 300+315 = 615 across
    bolt = trimesh.creation.cylinder(radius=6, height=90, sections=32)
    bolt.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    bolt.apply_translation([0, -309, Z_RING + 18])
    return [lug, bolt]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--sections", type=int, default=192)
    a = ap.parse_args()

    body = trimesh.creation.revolve(profile(), sections=a.sections)
    if body.volume < 0:
        body.invert()
    parts = [body] + bung(60, 205, 72, 58) + bung(120, 215, 44, 32) + bolt_lug()
    drum = trimesh.boolean.union(parts, engine="manifold")
    drum.export(a.out)
    print(f"wrote {a.out}: {len(drum.faces)} tris, watertight={drum.is_watertight}, "
          f"extents(mm)={np.round(drum.extents, 1)}, envelope volume={drum.volume / 1e6:.1f} L")


if __name__ == "__main__":
    main()
