"""UV texel atlas of a triangle mesh subset. NumPy only, no Isaac Sim required.

Every texel centre that lies inside a UV triangle is baked once into the
triangle index, its barycentric coordinates, the object-local position and
normal, and the world area it represents. The contamination model works on
these texels; the renderer maps them back to a texture.

Texture convention (same as image files and omni.ui dynamic textures, checked
in Isaac Sim 5.1): row 0 is the top of the image, i.e. v = 1.
Texel (row, col) centre: u = (col + 0.5) / W, v = 1 - (row + 0.5) / H.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

# A texel is "inside" a triangle when its smallest barycentric coordinate is
# at least -INSIDE_EPS (texels on a shared edge go to the first triangle).
INSIDE_EPS = 1e-7
# Overlap means a texel lies clearly inside two triangles (true UV overlap),
# not on the edge they share.
OVERLAP_EPS = 1e-3


@dataclass
class SurfaceAtlas:
    name: str
    shape: tuple            # (H, W)
    wrap: tuple             # (wrap_u, wrap_v)
    pixel: np.ndarray       # (N,) flat index row * W + col, ascending
    face: np.ndarray        # (N,) triangle index into the source triangle array
    bary: np.ndarray        # (N, 3) barycentric weights of the triangle corners
    position: np.ndarray    # (N, 3) object-local position
    normal: np.ndarray      # (N, 3) unit object-local normal
    area: np.ndarray        # (N,) surface area represented by the texel, m^2
    fill: np.ndarray        # (H, W) texel index incl. gutter pixels, -1 elsewhere
    stats: dict = field(default_factory=dict)

    @property
    def count(self):
        return len(self.pixel)

    @property
    def valid(self):
        mask = np.zeros(self.shape, dtype=bool)
        mask.flat[self.pixel] = True
        return mask

    def to_image(self, values, outside=np.nan, gutter=False, dtype=np.float32):
        """Scatter per-texel values to an (H, W) image.

        gutter=True also fills the dilated border around UV islands with the
        nearest texel value so bilinear texture sampling shows no seams.
        """
        values = np.asarray(values)
        if values.shape[0] != self.count:
            raise ValueError('One value per atlas texel is required')
        image = np.full(self.shape + values.shape[1:], outside, dtype=dtype)
        if gutter:
            filled = self.fill >= 0
            image[filled] = values[self.fill[filled]]
        else:
            image.reshape((-1,) + values.shape[1:])[self.pixel] = values
        return image

    def from_image(self, image):
        """Gather per-texel values from an (H, W) image."""
        image = np.asarray(image)
        if image.shape[:2] != self.shape:
            raise ValueError(f'Image shape {image.shape[:2]} does not match atlas {self.shape}')
        return image.reshape((-1,) + image.shape[2:])[self.pixel]


def triangulate(face_vertex_counts, face_vertex_indices):
    """Fan-triangulate polygons. Returns (triangles (T, 3), source face (T,),
    face-varying corner index (T, 3))."""
    counts = np.asarray(face_vertex_counts, dtype=np.int64)
    indices = np.asarray(face_vertex_indices, dtype=np.int64)
    if counts.sum() != len(indices) or np.any(counts < 3):
        raise ValueError('Invalid polygon description')
    if np.all(counts == 3):
        corners = np.arange(len(indices)).reshape(-1, 3)
        return indices.reshape(-1, 3), np.arange(len(counts)), corners
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    source = np.repeat(np.arange(len(counts)), counts - 2)
    first = np.repeat(starts, counts - 2)
    offset = np.concatenate([np.arange(1, n - 1) for n in counts])
    corners = np.stack([first, first + offset, first + offset + 1], axis=1)
    return indices[corners], source, corners


def triangle_areas(points, triangles):
    p = np.asarray(points, dtype=float)[np.asarray(triangles)]
    return .5 * np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1)


def bake(points, triangles, uv, normals=None, faces=None, shape=(1024, 1024),
         wrap=(False, False), gutter=4, name=''):
    """Bake texel centres of the selected triangles.

    points (V, 3), triangles (T, 3), uv (T, 3, 2) per triangle corner,
    normals (T, 3, 3) per corner or None (geometric normals), faces: indices
    of the triangles to bake (a GeomSubset) or None for all.
    """
    points = np.asarray(points, dtype=float)
    triangles = np.asarray(triangles, dtype=np.int64)
    uv = np.asarray(uv, dtype=float)
    if uv.shape != (len(triangles), 3, 2):
        raise ValueError('uv must have shape (T, 3, 2)')
    if normals is not None:
        normals = np.asarray(normals, dtype=float)
        if normals.shape != (len(triangles), 3, 3):
            raise ValueError('normals must have shape (T, 3, 3)')
    faces = np.arange(len(triangles)) if faces is None else np.unique(np.asarray(faces, dtype=np.int64))
    height, width = map(int, shape)
    if height <= 0 or width <= 0:
        raise ValueError('Atlas shape must be positive')
    wrap_u, wrap_v = map(bool, wrap)
    # Continuous pixel coordinates of the corners: x along u, y down from v = 1.
    px = np.empty_like(uv)
    px[..., 0] = uv[..., 0] * width - .5
    px[..., 1] = (1. - uv[..., 1]) * height - .5

    best_score = np.full((height, width), -np.inf)
    best_face = np.full((height, width), -1, dtype=np.int64)
    best_bary = np.zeros((height, width, 3))
    interior_hits = np.zeros((height, width), dtype=np.int32)
    degenerate = 0
    for t in faces:
        a, b, c = px[t]
        det = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(det) < 1e-12:
            degenerate += 1
            continue
        low = np.ceil(np.minimum(np.minimum(a, b), c) - 1e-9).astype(int)
        high = np.floor(np.maximum(np.maximum(a, b), c) + 1e-9).astype(int)
        xs = np.arange(low[0], high[0] + 1)
        ys = np.arange(low[1], high[1] + 1)
        if not len(xs) or not len(ys):
            continue
        gx, gy = np.meshgrid(xs, ys)
        l0 = ((b[1] - c[1]) * (gx - c[0]) + (c[0] - b[0]) * (gy - c[1])) / det
        l1 = ((c[1] - a[1]) * (gx - c[0]) + (a[0] - c[0]) * (gy - c[1])) / det
        l2 = 1. - l0 - l1
        score = np.minimum(np.minimum(l0, l1), l2)
        inside = score >= -INSIDE_EPS
        if not inside.any():
            continue
        cols, rows = gx[inside], gy[inside]
        if wrap_u:
            cols = np.mod(cols, width)
        if wrap_v:
            rows = np.mod(rows, height)
        keep = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
        cols, rows = cols[keep], rows[keep]
        s = score[inside][keep]
        weights = np.stack([l0[inside][keep], l1[inside][keep], l2[inside][keep]], axis=1)
        np.add.at(interior_hits, (rows, cols), (s > OVERLAP_EPS).astype(np.int32))
        better = s > best_score[rows, cols]
        rows, cols = rows[better], cols[better]
        best_score[rows, cols] = s[better]
        best_face[rows, cols] = t
        best_bary[rows, cols] = weights[better]

    pixel = np.flatnonzero(best_face >= 0)
    face = best_face.flat[pixel]
    bary = best_bary.reshape(-1, 3)[pixel]
    corners = points[triangles[face]]                        # (N, 3, 3)
    position = np.einsum('nk,nkj->nj', bary, corners)
    geometric = np.cross(points[triangles[:, 1]] - points[triangles[:, 0]],
                         points[triangles[:, 2]] - points[triangles[:, 0]])
    geometric /= np.maximum(np.linalg.norm(geometric, axis=1, keepdims=True), 1e-30)
    if normals is not None:
        normal = np.einsum('nk,nkj->nj', bary, normals[face])
        length = np.linalg.norm(normal, axis=1, keepdims=True)
        normal = np.where(length > 1e-12, normal / np.maximum(length, 1e-30), geometric[face])
    else:
        normal = geometric[face]

    tri_area = triangle_areas(points, triangles)
    texels_per_face = np.bincount(face, minlength=len(triangles))
    area = tri_area[face] / texels_per_face[face]

    fill = _dilate_index(pixel, (height, width), gutter, wrap_u, wrap_v)
    # Triangles too small to contain a texel centre keep their area: it goes to
    # the texel nearest to their UV centroid, so the area sum is conserved.
    missing = faces[texels_per_face[faces] == 0]
    lost_area = 0.
    if len(missing):
        centroid = px[missing].mean(axis=1)
        cols = np.rint(centroid[:, 0]).astype(int)
        rows = np.rint(centroid[:, 1]).astype(int)
        cols = np.mod(cols, width) if wrap_u else np.clip(cols, 0, width - 1)
        rows = np.mod(rows, height) if wrap_v else np.clip(rows, 0, height - 1)
        target = fill[rows, cols]
        unresolved = target < 0
        if unresolved.any() and len(pixel):
            # Rare: further than the gutter from every island. Brute force.
            vr, vc = np.divmod(pixel, width)
            for k in np.flatnonzero(unresolved):
                target[k] = int(np.argmin((vr - rows[k]) ** 2 + (vc - cols[k]) ** 2))
        resolved = target >= 0
        np.add.at(area, target[resolved], tri_area[missing][resolved])
        lost_area = float(tri_area[missing][~resolved].sum())

    surface_area = float(tri_area[faces].sum())
    stats = dict(triangles=int(len(faces)), degenerate_uv_triangles=int(degenerate),
                 texels=int(len(pixel)), texel_fraction=len(pixel) / (height * width),
                 overlap_texels=int(np.count_nonzero(interior_hits > 1)),
                 triangles_without_texel=int(len(missing)),
                 area_without_texel_m2=float(tri_area[missing].sum()) if len(missing) else 0.,
                 surface_area_m2=surface_area, atlas_area_m2=float(area.sum()),
                 lost_area_m2=lost_area,
                 mean_texel_size_mm=1000 * float(np.sqrt(surface_area / max(len(pixel), 1))))
    if normals is not None and len(pixel):
        stats['normal_vs_winding_agreement'] = float(np.mean(np.einsum('ij,ij->i', normal, geometric[face]) > 0))
    return SurfaceAtlas(name=name, shape=(height, width), wrap=(wrap_u, wrap_v), pixel=pixel,
                        face=face.astype(np.int32), bary=bary.astype(np.float32),
                        position=position.astype(np.float32), normal=normal.astype(np.float32),
                        area=area, fill=fill, stats=stats)


def _dilate_index(pixel, shape, steps, wrap_u, wrap_v):
    height, width = shape
    fill = np.full(shape, -1, dtype=np.int32)
    fill.flat[pixel] = np.arange(len(pixel), dtype=np.int32)
    for _ in range(max(0, int(steps))):
        empty = fill < 0
        if not empty.any():
            break
        grown = fill.copy()
        for axis, shift, wraps in ((0, 1, wrap_v), (0, -1, wrap_v), (1, 1, wrap_u), (1, -1, wrap_u)):
            rolled = np.roll(fill, shift, axis=axis)
            if not wraps:  # Do not pull values across a clamped texture border.
                edge = [slice(None), slice(None)]
                edge[axis] = 0 if shift > 0 else -1
                rolled[tuple(edge)] = -1
            take = empty & (grown < 0) & (rolled >= 0)
            grown[take] = rolled[take]
        fill = grown
    return fill
