"""ContaminationManager: surface contamination of registered objects, washed by
the spray. The model (maps, coverage, law, metrics) is NumPy and runs without
Isaac Sim; USD reading and the Warp backend are imported lazily, and drawing
the result on the material is a separate renderer (contamination_render).

Per update:
  update_spray_coverage()   which texels the spray reaches now (texel gather,
                            one visibility ray per texel; spray_coverage)
  apply_decontamination(dt) C <- max(0, C - k I dt) on those texels
  update_material()         push changed maps to the renderers (throttled by
                            the caller, independent of the physics rate)
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

from drum_decon.contamination_model import (Classifier, DeconParams, SurfaceMap, decontamination_rate,
                                         generate_initial, intensity)
from drum_decon.spray_coverage import NumpyBackend, SprayState, to_local
from drum_decon.surface_atlas import bake, triangle_areas, triangulate


@dataclass
class MeshData:
    """Triangle mesh in object-local coordinates."""
    points: np.ndarray                     # (V, 3)
    triangles: np.ndarray                  # (T, 3)
    uv: np.ndarray                         # (T, 3, 2) per corner
    normals: np.ndarray | None = None      # (T, 3, 3) per corner
    subsets: dict = field(default_factory=dict)   # name -> triangle indices


def read_usd_mesh(stage, mesh_path, uv_primvar='st'):
    """Triangulated UsdGeom.Mesh with face-varying (or vertex) st and normals,
    and its GeomSubsets mapped to triangle indices."""
    from pxr import UsdGeom
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(mesh_path))
    if not mesh:
        raise ValueError(f'Not a UsdGeom.Mesh: {mesh_path}')
    points = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
    triangles, source, corners = triangulate(mesh.GetFaceVertexCountsAttr().Get(),
                                             mesh.GetFaceVertexIndicesAttr().Get())

    def per_corner(values, interpolation, name):
        values = np.asarray(values, dtype=float)
        if interpolation == UsdGeom.Tokens.faceVarying:
            return values[corners]
        if interpolation in (UsdGeom.Tokens.vertex, UsdGeom.Tokens.varying):
            return values[triangles]
        if interpolation == UsdGeom.Tokens.uniform:
            return np.repeat(values[source][:, None], 3, axis=1)
        raise ValueError(f'{mesh_path}: unsupported {name} interpolation {interpolation}')

    primvar = UsdGeom.PrimvarsAPI(mesh).GetPrimvar(uv_primvar)
    if not primvar or not primvar.HasValue():
        raise ValueError(f'{mesh_path}: no {uv_primvar} primvar; UV maps need texture coordinates')
    uv = per_corner(primvar.ComputeFlattened(), primvar.GetInterpolation(), uv_primvar)
    normals = None
    if mesh.GetNormalsAttr().HasValue():
        normals = per_corner(mesh.GetNormalsAttr().Get(), mesh.GetNormalsInterpolation(), 'normals')
    face_to_triangles = {}
    for t, f in enumerate(source):
        face_to_triangles.setdefault(int(f), []).append(t)
    subsets = {}
    for subset in UsdGeom.Subset.GetAllGeomSubsets(UsdGeom.Imageable(mesh)):
        faces = subset.GetIndicesAttr().Get() or []
        subsets[subset.GetPrim().GetName()] = np.array(
            [t for f in faces for t in face_to_triangles.get(int(f), [])], dtype=np.int64)
    return MeshData(points, triangles, uv, normals, subsets)


def usd_world_from_local(stage, prim_path):
    """Callable returning the prim's current local-to-world matrix (column-vector 4x4)."""
    from pxr import UsdGeom
    prim = stage.GetPrimAtPath(prim_path)

    def current():
        return np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim), dtype=float).T
    return current


@dataclass
class TrackedObject:
    name: str
    prim_path: str
    mesh: MeshData
    subsets: list
    atlases: dict
    maps: dict
    offsets: dict                          # subset -> (start, stop) in the concatenated texels
    positions: np.ndarray
    normals: np.ndarray
    areas: np.ndarray
    backend: object
    world_from_local: object               # callable -> 4x4
    hits: object = None
    spray: SprayState | None = None
    renderers: list = field(default_factory=list)
    history: list = field(default_factory=list)   # (time, rate %)
    time_to: dict = field(default_factory=dict)   # rate threshold -> first time reached


class ContaminationManager:
    """Spec interface: register_object, initialize_contamination,
    get_contamination_map, update_spray_coverage, apply_decontamination,
    update_material, get_contamination_class, get_decontamination_rate, reset."""

    def __init__(self, params=None, classifier=None, backend='auto', device='cuda:0', stage=None,
                 spray_source=None, rate_thresholds=(50., 90., 99.)):
        self.params = params or DeconParams()
        self.params.validate()
        self.classifier = classifier or Classifier()
        self.backend_kind = backend
        self.device = device
        self.stage = stage
        self.spray_source = spray_source            # callable -> SprayState (e.g. a NozzleController adapter)
        self.objects = {}
        self.time = 0.
        self.rate_thresholds = tuple(rate_thresholds)
        self.stats = dict(coverage_updates=0, decon_updates=0, material_updates=0, hits_last=0, hits_max=0,
                          spray_seconds=0.)

    # ---------------------------------------------------------- registration
    def register_object(self, prim_path, mesh_path=None, subsets=('side', 'top'), resolution=(1024, 1024),
                        wrap=None, name=None, gutter=4):
        """Register a USD mesh: prim_path is the moving object (its transform is
        read every update), mesh_path the UsdGeom.Mesh under it (default: the
        prim itself). Only the named GeomSubsets get a contamination map; every
        triangle still occludes the spray."""
        if self.stage is None:
            raise RuntimeError('register_object needs a USD stage; use register_mesh without one')
        mesh_path = mesh_path or prim_path
        mesh = read_usd_mesh(self.stage, mesh_path)
        return self.register_mesh(name or str(prim_path).rstrip('/').split('/')[-1], mesh, subsets, resolution,
                                  wrap, usd_world_from_local(self.stage, mesh_path), prim_path=prim_path,
                                  gutter=gutter)

    def register_mesh(self, name, mesh, subsets=None, resolution=(1024, 1024), wrap=None,
                      world_from_local=None, prim_path='', gutter=4):
        """Register mesh data directly (tests, procedural objects).
        resolution / wrap: one value for all subsets or {subset: value};
        wrap is (wrap_u, wrap_v), e.g. a cylinder side wraps in u."""
        if name in self.objects:
            raise ValueError(f'Object {name} is already registered')
        subsets = list(subsets) if subsets else (list(mesh.subsets) or ['all'])
        atlases, maps, offsets, start = {}, {}, {}, 0
        for subset in subsets:
            faces = None if subset == 'all' and subset not in mesh.subsets else mesh.subsets.get(subset)
            if faces is None and subset != 'all':
                raise ValueError(f'{name}: no GeomSubset {subset!r} (have {sorted(mesh.subsets)})')
            shape = resolution.get(subset, (1024, 1024)) if isinstance(resolution, dict) else resolution
            subset_wrap = (wrap or {}).get(subset, (False, False)) if isinstance(wrap, dict) or wrap is None else wrap
            atlas = bake(mesh.points, mesh.triangles, mesh.uv, mesh.normals, faces, shape, subset_wrap, gutter,
                         name=f'{name}/{subset}')
            if atlas.count == 0:
                raise ValueError(f'{name}/{subset}: no texel inside the UV layout')
            atlases[subset], maps[subset] = atlas, SurfaceMap(atlas)
            offsets[subset] = (start, start + atlas.count)
            start += atlas.count
        positions = np.concatenate([atlases[s].position for s in subsets]).astype(float)
        normals = np.concatenate([atlases[s].normal for s in subsets]).astype(float)
        areas = np.concatenate([atlases[s].area for s in subsets])
        backend = self._make_backend(mesh, positions, normals)
        if world_from_local is None:
            world_from_local = np.eye(4)
        transform = world_from_local if callable(world_from_local) else (lambda m=np.asarray(world_from_local): m)
        self.objects[name] = TrackedObject(name, prim_path, mesh, subsets, atlases, maps, offsets, positions,
                                           normals, areas, backend, transform)
        return name

    def _make_backend(self, mesh, positions, normals):
        kind = self.backend_kind
        if kind in ('auto', 'warp'):
            try:
                from drum_decon.spray_coverage import WarpBackend
                return WarpBackend(mesh.points, mesh.triangles, positions, normals, device=self.device)
            except Exception:
                if kind == 'warp':
                    raise
        return NumpyBackend(mesh.points, mesh.triangles, positions, normals)

    def add_renderer(self, name, renderer):
        """renderer.update(surface_maps: {subset: SurfaceMap}, classifier) is called by update_material."""
        self.objects[name].renderers.append(renderer)

    # ---------------------------------------------------------- contamination
    def initialize_contamination(self, spec=None, name=None, values=None):
        """Initial map from a spec (contamination_model.generate_initial:
        uniform / random / patches, object-local) or explicit per-texel values
        ({subset: array}). The noise is defined in object space, so it is
        continuous across subsets and UV seams."""
        for obj in self._selected(name):
            if values is not None:
                for subset in obj.subsets:
                    obj.maps[subset].set_initial(values[subset])
            else:
                initial = generate_initial(obj.positions, obj.areas, spec or {'mode': 'uniform', 'level': 1.},
                                           self.classifier.clean_threshold)
                for subset, (a, b) in obj.offsets.items():
                    obj.maps[subset].set_initial(initial[a:b])
            obj.hits, obj.history, obj.time_to = None, [], {}
        self.time = 0.

    def get_contamination_map(self, name, subset, initial=False, outside=np.nan):
        """(H, W) float image of C in [0, 1]; texels outside the UV layout = outside."""
        return self.objects[name].maps[subset].image(initial=initial, outside=outside)

    def get_contamination_class(self, name, subset=None):
        """Class image (H, W) int8 (-1 outside) for one subset, or area per
        class {class name: m^2} over the object when subset is None."""
        obj = self.objects[name]
        if subset is not None:
            surface = obj.maps[subset]
            classes = self.classifier.classify(surface.c).astype(np.int8)
            return surface.atlas.to_image(classes, outside=-1, dtype=np.int8)
        total = sum(obj.maps[s].class_area(self.classifier) for s in obj.subsets)
        return dict(zip(self.classifier.names, map(float, total)))

    def get_decontamination_rate(self, name=None, subset=None):
        """R = (1 - remaining / initial) * 100 over the area; None when nothing
        was contaminated at the start (rate undefined)."""
        initial = remaining = 0.
        for obj in self._selected(name):
            for s in ([subset] if subset else obj.subsets):
                initial += obj.maps[s].amount(initial=True)
                remaining += obj.maps[s].amount()
        return decontamination_rate(initial, remaining)

    # ---------------------------------------------------------- spray
    def update_spray_coverage(self, spray=None):
        """Coverage of the current spray pose for every object. spray: a
        SprayState, or None to ask the spray source. Returns {name: hit count}."""
        if spray is None:
            if self.spray_source is None:
                raise RuntimeError('No spray given and no spray source set')
            spray = self.spray_source()
        spray = spray.validated()
        counts = {}
        for obj in self.objects.values():
            obj.spray = spray
            if not spray.enabled or spray.velocity <= 0:
                obj.hits = None
                counts[obj.name] = 0
                continue
            local = to_local(spray, obj.world_from_local(), compensate_gravity=self.params.gravity_compensation)
            obj.hits = obj.backend.query(local, self.params)
            counts[obj.name] = len(obj.hits.index)
        self.stats['coverage_updates'] += 1
        self.stats['hits_last'] = sum(counts.values())
        self.stats['hits_max'] = max(self.stats['hits_max'], self.stats['hits_last'])
        return counts

    def apply_decontamination(self, dt):
        """C <- max(0, C - k I dt) on the texels of the last coverage update.
        Returns the removed area-weighted amount (m^2 of C = 1)."""
        if not math.isfinite(dt) or dt < 0:
            raise ValueError('dt must be finite and nonnegative')
        removed = 0.
        sprayed = False
        for obj in self.objects.values():
            if obj.hits is not None and len(obj.hits.index) and obj.spray is not None:
                sprayed = True
                values = intensity(obj.hits.distance, obj.hits.cos_incidence, obj.hits.radial_fraction,
                                   obj.spray, self.params)
                for subset, (a, b) in obj.offsets.items():
                    inside = (obj.hits.index >= a) & (obj.hits.index < b)
                    if inside.any():
                        removed += obj.maps[subset].apply(obj.hits.index[inside] - a, values[inside], dt,
                                                          self.params.k)
        self.time += dt
        if sprayed:
            self.stats['spray_seconds'] += dt
        for obj in self.objects.values():
            rate = self.get_decontamination_rate(obj.name)
            if rate is not None:
                if not obj.history or obj.history[-1][1] != rate or self.time - obj.history[-1][0] >= 1.:
                    obj.history.append((self.time, rate))
                for threshold in self.rate_thresholds:
                    if rate >= threshold and threshold not in obj.time_to:
                        obj.time_to[threshold] = self.time
        self.stats['decon_updates'] += 1
        return removed

    def update_material(self, force=False):
        """Push maps whose content changed to the registered renderers."""
        pushed = 0
        for obj in self.objects.values():
            for renderer in obj.renderers:
                if renderer.update(obj.maps, self.classifier, force=force):
                    pushed += 1
        if pushed:
            self.stats['material_updates'] += 1
        return pushed

    def reset(self, name=None):
        """Back to the initial contamination (maps, dose, metrics)."""
        for obj in self._selected(name):
            for surface in obj.maps.values():
                surface.reset()
            obj.hits, obj.history, obj.time_to = None, [], {}
        if name is None:
            self.time = 0.
            self.stats.update(spray_seconds=0.)

    # ---------------------------------------------------------- metrics
    def metrics(self, name=None):
        """Area-weighted summary per object and subset."""
        clean = self.classifier.clean_threshold
        result = {}
        for obj in self._selected(name):
            subsets = {}
            for subset in obj.subsets:
                surface = obj.maps[subset]
                area = surface.area
                total = float(area.sum())
                contaminated0 = surface.c0 > clean
                subsets[subset] = dict(
                    texels=surface.atlas.count, area_m2=round(total, 5),
                    initial_amount_m2=round(surface.amount(initial=True), 6),
                    remaining_amount_m2=round(surface.amount(), 6),
                    decontamination_rate_pct=_round(decontamination_rate(surface.amount(initial=True),
                                                                         surface.amount())),
                    initially_contaminated_area_m2=round(float(area[contaminated0].sum()), 5),
                    contaminated_area_m2=round(float(area[surface.c > clean].sum()), 5),
                    sprayed_area_fraction=round(float(area[surface.dose > 0].sum() / total), 4),
                    sprayed_contaminated_fraction=_round(float(area[contaminated0 & (surface.dose > 0)].sum() /
                                                               area[contaminated0].sum())
                                                         if contaminated0.any() else None),
                    mean_c=round(float((surface.c * area).sum() / total), 5),
                    max_c=round(float(surface.c.max()), 4),
                    class_area_m2=dict(zip(self.classifier.names, np.round(surface.class_area(self.classifier), 5).tolist())),
                    initial_class_area_m2=dict(zip(self.classifier.names, np.round(
                        surface.class_area(self.classifier, initial=True), 5).tolist())),
                    atlas=surface.atlas.stats)
            result[obj.name] = dict(prim_path=obj.prim_path, subsets=subsets,
                                    decontamination_rate_pct=_round(self.get_decontamination_rate(obj.name)),
                                    time_to_rate_s={f'{k:g}%': round(v, 2) for k, v in sorted(obj.time_to.items())},
                                    history=[(round(t, 2), round(r, 3)) for t, r in obj.history[::max(1, len(obj.history) // 200)]])
        return result

    def _selected(self, name):
        if name is None:
            return list(self.objects.values())
        return [self.objects[name]]


def _round(value, digits=3):
    return None if value is None else round(float(value), digits)


def surface_area(mesh, subset):
    return float(triangle_areas(mesh.points, mesh.triangles[mesh.subsets[subset]]).sum())
