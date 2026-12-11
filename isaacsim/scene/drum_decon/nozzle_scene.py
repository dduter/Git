"""Wash station scene: drain basin with grating, the robot cell, the spray nozzle and the water (PBD) system.

The basin is generated here (wash_basin); the robot and its mount (pedestal, or a booth with the robot on
the ceiling) come from the `cell` given to build(). The scene file is rebuilt on every run."""
from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade
from omni.physx.scripts import particleUtils, physicsUtils

from drum_decon.nozzle_controller import validate_config

PARTICLES = '/World/ParticleSystem/WaterParticles'


def revolve(stage, path, origin, axis, profile, segments, color, caps=(False, False)):
    """Mesh of a profile [(distance along the axis, radius), ...] turned about the axis.
    segments 6 gives a hexagonal part (nut, nozzle body). caps: close the first / last ring."""
    axis = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    side = np.cross(axis, np.eye(3)[np.argmin(np.abs(axis))])
    side /= np.linalg.norm(side)
    up = np.cross(axis, side)
    angles = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    points, counts, indices = [], [], []
    for distance, radius in profile:
        for angle in angles:
            point = np.asarray(origin, dtype=float) + axis * distance + radius * (np.cos(angle) * side + np.sin(angle) * up)
            points.append(Gf.Vec3f(*map(float, point)))
    for ring in range(len(profile) - 1):
        for i in range(segments):
            j = (i + 1) % segments
            indices.extend((ring * segments + i, ring * segments + j, (ring + 1) * segments + j, (ring + 1) * segments + i))
            counts.append(4)
    for closed, ring in zip(caps, (0, len(profile) - 1)):
        if closed:
            indices.extend(ring * segments + i for i in range(segments))
            counts.append(segments)
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr('none')
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    return mesh


def spray_lance(stage, nozzle_path, axis, length):
    """A spray nozzle as fitted to a wash robot, along the spray axis from the flange centre: swivel
    ball joint, hexagonal coupling nut, thin lance pipe, hexagonal nozzle body and a tapered tip with
    its orifice. Visual only (no collider), like the tube it replaces. length: flange centre to the tip."""
    if length < .09:
        raise ValueError('nozzle_length of the lance must be at least 0.09 m')
    steel, dark, brass = (.74, .76, .78), (.33, .34, .36), (.78, .62, .28)
    swivel = UsdGeom.Sphere.Define(stage, nozzle_path + '/Swivel')
    swivel.CreateRadiusAttr(.017)
    swivel.CreateExtentAttr([Gf.Vec3f(-.017), Gf.Vec3f(.017)])
    swivel.CreateDisplayColorAttr([Gf.Vec3f(*dark)])
    origin = (0., 0., 0.)
    revolve(stage, nozzle_path + '/Coupling', origin, axis, [(.012, .016), (.030, .016)], 6, dark, (True, True))
    # 'Body' is the lance pipe (15 mm); the name is the one the tube had.
    revolve(stage, nozzle_path + '/Body', origin, axis, [(.030, .0075), (length - .042, .0075)], 20, steel)
    revolve(stage, nozzle_path + '/NozzleBody', origin, axis, [(length - .042, .014), (length - .024, .014)], 6, brass,
            (True, True))
    revolve(stage, nozzle_path + '/Tip', origin, axis,
            [(length - .024, .011), (length - .008, .011), (length, .007), (length, .004), (length - .012, .004)],
            20, brass, (False, True))


def wash_basin(stage, basin, contact):
    """Drainage platform: a shallow basin with deck bars on a 0.1 m pitch (one on the centre line), cross
    bars under them and a hazard stripe along one edge. basin: dict(center_xy, size_xy).
    Returns (centre, size) of the basin box; build() makes its bottom and walls."""
    (bx, by), (bw, bd) = basin['center_xy'], basin['size_xy']
    looks = {}
    for name, color, metallic in (('DarkSteel', (.12, .16, .19), .8), ('Yellow', (.92, .6, .015), .1),
                                  ('Black', (.018, .025, .032), .2)):
        material = UsdShade.Material.Define(stage, f'/World/Looks/{name}')
        shader = UsdShade.Shader.Define(stage, f'/World/Looks/{name}/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.32)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        looks[name] = material

    def part(name, center, size, look, collision):
        geom = UsdGeom.Cube.Define(stage, f'/World/Drainage/{name}')
        geom.CreateSizeAttr(1.)
        geom.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
        geom.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
        binding = UsdShade.MaterialBindingAPI.Apply(geom.GetPrim())
        binding.Bind(looks[look])
        if collision:
            UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
            binding.Bind(contact, materialPurpose='physics')

    reach = round((bw / 2 - .1) / .1)
    for i, k in enumerate(range(-reach, reach + 1)):
        part(f'Grate{i}', (bx + k * .1, by, .295), (.035, bd - .1, .07), 'DarkSteel', True)
    for i, y in enumerate(np.linspace(by - bd / 2 + .1, by + bd / 2 - .1, round((bd - .2) / .2) + 1)):
        part(f'Crossbar{i}', (bx, float(y), .27), (bw - .1, .025, .04), 'DarkSteel', False)
    count = round(bw / .24)
    piece = bw / count
    for i in range(count):
        part(f'Hazard{i}', (bx - bw / 2 + (i + .5) * piece, by - bd / 2 - .04, .035), (piece, .14, .04),
             'Yellow' if i % 2 else 'Black', False)
    return np.array([bx, by, .13]), np.array([bw, bd, .26]), 2 * reach + 1


def build(root, cfg, cell):
    """Writes the wash station scene and returns (path, metadata).
    root: directory the paths in `cell` are relative to (isaacsim/). cfg: config/nozzle_spray.yaml (with the
    nozzle mount of the cell merged in). cell: dict(output, asset, position, yaw_deg, mount, home, pedestal, booth).
    - mount 'floor': the base stands at `position` on a pedestal dict(radius, plate_radius, plate_thickness).
    - mount 'ceiling': the robot hangs upside down from `position` under a booth dict(wall_axis, half_span,
      half_depth, wall_thickness, ceiling_thickness, mount_plate=dict(radius, thickness)): a ceiling on
      two walls, the other two sides open.
    - home: {joint prim path: degrees}, the joint state the articulation starts in.
    The robot asset is referenced by a path relative to the scene file."""
    validate_config(cfg)
    root = Path(root)
    output = root / cell['output']
    output.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.FindOrOpen(str(output)) if output.is_file() else None
    if layer:
        layer.Clear()
    else:
        layer = Sdf.Layer.CreateNew(str(output))
    stage = Usd.Stage.Open(layer)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, '/World').GetPrim())
    UsdGeom.SetStageUpAxis(stage, 'Z')
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.)
    stage.SetTimeCodesPerSecond(cfg['physics_hz'])
    UsdGeom.Scope.Define(stage, '/World/Looks')
    # Geometry/materials below use a shared static collider material.
    contact = UsdShade.Material.Define(stage, '/World/Looks/Contact')
    api = UsdPhysics.MaterialAPI.Apply(contact.GetPrim())
    api.CreateStaticFrictionAttr(.4)
    api.CreateDynamicFrictionAttr(.3)
    api.CreateRestitutionAttr(0.)
    center, size, grates = wash_basin(stage, cfg['wash_basin'], contact)

    def box(path, center, size, color):
        geom = UsdGeom.Cube.Define(stage, path)
        geom.CreateSizeAttr(1.)
        geom.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
        geom.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
        geom.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
        PhysxSchema.PhysxCollisionAPI.Apply(geom.GetPrim()).CreateContactOffsetAttr(.003)
        UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(contact, materialPurpose='physics')
        return geom

    low, high = center - size / 2, center + size / 2
    thickness = cfg['basin_wall_thickness']
    if thickness >= min(size):
        raise ValueError('basin_wall_thickness exceeds basin dimensions')
    box('/World/Drainage/Bottom', [center[0], center[1], low[2] + thickness / 2],
        [size[0], size[1], thickness], (.12, .16, .19))
    for axis in (0, 1):
        for side, edge in enumerate((low[axis], high[axis])):
            wall_center, wall_size = center.copy(), size.copy()
            wall_center[axis] = edge + (thickness / 2 if side == 0 else -thickness / 2)
            wall_size[axis] = thickness
            box(f'/World/Drainage/Wall{axis}_{side}', wall_center, wall_size, (.12, .16, .19))
    drain_bounds = [list(low + [thickness, thickness, 0]), list(high - [thickness, thickness, 0])]
    drain_bounds[0][2], drain_bounds[1][2] = cfg['drain_height_range']
    if not low[2] + thickness <= drain_bounds[0][2] < drain_bounds[1][2] < high[2]:
        raise ValueError('drain_height_range must lie above the basin bottom and below the grates')
    drain = UsdGeom.Cube.Define(stage, '/World/Drainage/RemovalRegion')
    drain.CreateSizeAttr(1.)
    drain.AddTranslateOp().Set(Gf.Vec3d(*np.mean(drain_bounds, axis=0)))
    drain.AddScaleOp().Set(Gf.Vec3f(*(np.array(drain_bounds[1]) - drain_bounds[0])))
    drain.CreateVisibilityAttr('invisible')  # Query volume, deliberately no collider.
    box('/World/Ground', [-9.5, -11.5, -.06], [13., 9., .1], (.17, .19, .21))

    robot_pose = dict(xyz=list(map(float, cell['position'])), yaw_deg=float(cell.get('yaw_deg', 0.)))
    asset = root / cell['asset']
    pedestal = cell.get('pedestal')
    if pedestal:
        x, y, top = robot_pose['xyz']
        inside = bool(np.all(np.abs(np.array([x, y]) - center[:2]) < size[:2] / 2 - thickness))
        bottom = low[2] + thickness if inside else 0.      # on the basin floor, through the grating
        plate = pedestal['plate_thickness']
        for name, radius, z0, z1, color in (('Column', pedestal['radius'], bottom, top - plate, (.30, .32, .34)),
                                            ('Plate', pedestal['plate_radius'], top - plate, top, (.20, .21, .23))):
            if z1 <= z0:
                raise ValueError('the pedestal top must be above its foot')
            part = UsdGeom.Cylinder.Define(stage, f'/World/Pedestal/{name}')
            part.CreateAxisAttr('Z')
            part.CreateRadiusAttr(float(radius))
            part.CreateHeightAttr(float(z1 - z0))
            part.CreateExtentAttr([Gf.Vec3f(-radius, -radius, -(z1 - z0) / 2), Gf.Vec3f(radius, radius, (z1 - z0) / 2)])
            part.AddTranslateOp().Set(Gf.Vec3d(x, y, (z0 + z1) / 2))
            part.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            UsdPhysics.CollisionAPI.Apply(part.GetPrim())
            PhysxSchema.PhysxCollisionAPI.Apply(part.GetPrim()).CreateContactOffsetAttr(.003)
            UsdShade.MaterialBindingAPI.Apply(part.GetPrim()).Bind(contact, materialPurpose='physics')
    booth = cell.get('booth')
    if booth:
        x, y, base_z = robot_pose['xyz']
        plate = booth['mount_plate']
        ceiling = base_z + plate['thickness']
        axis = 'xy'.index(booth['wall_axis'])
        ground, concrete = -.01, (.62, .64, .66)
        if ceiling <= high[2]:
            raise ValueError('the booth ceiling must be above the basin')
        for name, sign in (('WallA', 1), ('WallB', -1)):
            wall_center = np.array([center[0], center[1], (ground + ceiling) / 2])
            wall_center[axis] += sign * (booth['half_span'] + booth['wall_thickness'] / 2)
            wall_size = np.array([2 * booth['half_depth'], 2 * booth['half_depth'], ceiling - ground])
            wall_size[axis] = booth['wall_thickness']
            box(f'/World/Booth/{name}', wall_center, wall_size, concrete)
        slab = np.array([2 * booth['half_depth'], 2 * booth['half_depth'], booth['ceiling_thickness']])
        slab[axis] = 2 * (booth['half_span'] + booth['wall_thickness'])
        box('/World/Booth/Ceiling', [center[0], center[1], ceiling + booth['ceiling_thickness'] / 2], slab, concrete)
        mount = UsdGeom.Cylinder.Define(stage, '/World/Booth/MountPlate')
        mount.CreateAxisAttr('Z')
        mount.CreateRadiusAttr(float(plate['radius']))
        mount.CreateHeightAttr(float(plate['thickness']))
        mount.CreateExtentAttr([Gf.Vec3f(-plate['radius'], -plate['radius'], -plate['thickness'] / 2),
                                Gf.Vec3f(plate['radius'], plate['radius'], plate['thickness'] / 2)])
        mount.AddTranslateOp().Set(Gf.Vec3d(x, y, base_z + plate['thickness'] / 2))
        mount.CreateDisplayColorAttr([Gf.Vec3f(.20, .21, .23)])
    if not asset.is_file():
        raise FileNotFoundError(asset)
    robot = UsdGeom.Xform.Define(stage, '/World/RobotArm')
    # Relative to the scene file, so the scene opens from any checkout.
    robot.GetPrim().GetReferences().AddReference(Path(os.path.relpath(asset, output.parent)).as_posix())
    robot.ClearXformOpOrder()
    robot.AddTranslateOp().Set(Gf.Vec3d(*robot_pose['xyz']))
    robot.AddRotateZOp().Set(robot_pose['yaw_deg'])
    if cell.get('mount', 'floor') == 'ceiling':
        robot.AddRotateXOp().Set(180.)      # same pose as wash_trajectory.cell_base
        robot_pose['mount'] = 'ceiling'
    cache = UsdGeom.XformCache()
    for p in Usd.PrimRange(robot.GetPrim()):
        if p.IsA(UsdPhysics.Scene):
            p.SetActive(False)
        if p.IsA(UsdPhysics.FixedJoint):
            joint = UsdPhysics.FixedJoint(p)
            targets = joint.GetBody1Rel().GetTargets()
            if not joint.GetBody0Rel().GetTargets() and targets:
                matrix = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(targets[0]))
                joint.CreateLocalPos0Attr(Gf.Vec3f(matrix.Transform(Gf.Vec3d(joint.GetLocalPos1Attr().Get() or Gf.Vec3f(0)))))
                joint.CreateLocalRot0Attr(Gf.Quatf(matrix.ExtractRotation().GetQuat() * Gf.Quatd(joint.GetLocalRot1Attr().Get() or Gf.Quatf(1))))
    for joint_path, angle in (cell.get('home') or {}).items():
        joint = stage.GetPrimAtPath(joint_path)
        if not joint.IsA(UsdPhysics.RevoluteJoint):
            raise ValueError(f'home: no revolute joint at {joint_path}')
        state = PhysxSchema.JointStateAPI.Apply(joint, 'angular')
        state.CreatePositionAttr(float(angle))
        state.CreateVelocityAttr(0.)
        UsdPhysics.DriveAPI.Apply(joint, 'angular').CreateTargetPositionAttr(float(angle))
    ee_path = '/World/RobotArm/' + cfg['end_effector_link']
    if not stage.GetPrimAtPath(ee_path).HasAPI(UsdPhysics.RigidBodyAPI):
        raise ValueError(f'End effector rigid link missing: {ee_path}')
    nozzle_path = ee_path + '/Nozzle'
    nozzle = UsdGeom.Xform.Define(stage, nozzle_path)
    nozzle.AddTranslateOp().Set(Gf.Vec3d(*cfg['mount_translation']))
    nozzle.AddRotateXYZOp().Set(Gf.Vec3f(*cfg['mount_rotation_xyz_deg']))
    axis = np.asarray(cfg['local_spray_axis'], dtype=float)
    axis /= np.linalg.norm(axis)
    if cfg.get('nozzle_shape', 'tube') == 'lance':
        spray_lance(stage, nozzle_path, axis, cfg['nozzle_length'])
    else:
        # Hollow tube mesh aligned to configurable spray axis; the outlet is open.
        side = np.cross(axis, np.eye(3)[np.argmin(np.abs(axis))])
        side /= np.linalg.norm(side)
        up = np.cross(axis, side)
        points, indices = [], []
        segments = 32
        for radius in (cfg['nozzle_radius'] * 1.5, cfg['nozzle_radius']):
            for distance in (0., cfg['nozzle_length']):
                for angle in np.linspace(0, 2 * np.pi, segments, endpoint=False):
                    point = axis * distance + radius * (np.cos(angle) * side + np.sin(angle) * up)
                    points.append(Gf.Vec3f(*map(float, point)))
        for i in range(segments):
            j = (i + 1) % segments
            for face in ((i, j, segments+j, segments+i),
                         (2*segments+i, 3*segments+i, 3*segments+j, 2*segments+j),
                         (i, 2*segments+i, 2*segments+j, j),
                         (segments+i, segments+j, 3*segments+j, 3*segments+i)):
                indices.extend(face)
        body = UsdGeom.Mesh.Define(stage, nozzle_path + '/Body')
        body.CreatePointsAttr(points)
        body.CreateFaceVertexCountsAttr([4] * (segments * 4))
        body.CreateFaceVertexIndicesAttr(indices)
        body.CreateSubdivisionSchemeAttr('none')
        body.CreateDoubleSidedAttr(True)
        body.CreateDisplayColorAttr([Gf.Vec3f(.72, .65, .35)])
    emitter_path = nozzle_path + '/EmitterOrigin'
    UsdGeom.Xform.Define(stage, emitter_path).AddTranslateOp().Set(Gf.Vec3d(*(axis * (cfg['nozzle_length'] + .01))))

    physics = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    physics.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    physics.CreateGravityMagnitudeAttr(9.81)
    scene_api = PhysxSchema.PhysxSceneAPI.Apply(physics.GetPrim())
    scene_api.CreateEnableGPUDynamicsAttr(True)
    scene_api.CreateBroadphaseTypeAttr('GPU')
    scene_api.CreateTimeStepsPerSecondAttr(cfg['physics_hz'])
    scene_api.CreateEnableEnhancedDeterminismAttr(False)
    fluid_rest = cfg['particle_spacing'] / 2
    particle_contact = fluid_rest / (.99 * .6)
    system = particleUtils.add_physx_particle_system(
        stage, '/World/ParticleSystem', simulation_owner='/World/PhysicsScene',
        particle_contact_offset=particle_contact, fluid_rest_offset=fluid_rest,
        solid_rest_offset=.99 * particle_contact,
        contact_offset=cfg.get('collision_contact_offset', particle_contact),
        rest_offset=.99 * particle_contact, enable_ccd=True,
        solver_position_iterations=cfg['solver_position_iterations'],
        max_neighborhood=cfg['max_neighborhood'], non_particle_collision_enabled=True)
    # Water vs. the robot carrying the nozzle. With collision on, one particle
    # resting on a moving articulation link made every PhysX step 4-5x slower,
    # and the robot's 32 solver iterations made floor water stick and pool
    # Filtered, water passes through it.
    robot_filter = []
    if not cfg['robot_particle_collision']:
        robot_filter = [p.GetPath() for p in Usd.PrimRange(robot.GetPrim()) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        if not robot_filter:
            raise ValueError('No robot rigid links to filter from particle collision')
        UsdPhysics.FilteredPairsAPI.Apply(system.GetPrim()).CreateFilteredPairsRel().SetTargets(robot_filter)
    material_path = '/World/ParticleSystem/WaterMaterial'
    particleUtils.add_pbd_particle_material(stage, material_path,
        density=cfg['fluid_density'], viscosity=cfg['viscosity'], cohesion=cfg['cohesion'],
        surface_tension=cfg['surface_tension'], friction=cfg['friction'], damping=cfg['damping'])
    physicsUtils.add_physics_material_to_prim(stage, system.GetPrim(), material_path)
    particle_prim = particleUtils.add_physx_particleset_pointinstancer(
        stage, Sdf.Path(PARTICLES), [], [], Sdf.Path('/World/ParticleSystem'), self_collision=True, fluid=True,
        particle_group=0, particle_mass=0., density=cfg['fluid_density'], num_prototypes=0)
    particles = UsdGeom.PointInstancer(particle_prim)
    particles.GetPrim().CreateAttribute('physxParticle:maxParticles', Sdf.ValueTypeNames.Int).Set(cfg['max_particles'])
    prototype = UsdGeom.Sphere.Define(stage, PARTICLES + '/Droplet')
    prototype.CreateRadiusAttr(fluid_rest)
    prototype.CreateDisplayColorAttr([Gf.Vec3f(.06, .42, .86)])
    particles.GetPrototypesRel().AddTarget(prototype.GetPath())
    if cfg['smoothing']:
        particleUtils.add_physx_particle_smoothing(stage, system.GetPath(), strength=1.)
    if cfg['anisotropy']:
        particleUtils.add_physx_particle_anisotropy(stage, system.GetPath(), scale=1.)
    if cfg['isosurface']:
        particleUtils.add_physx_particle_isosurface(stage, system.GetPath(),
            enabled=False,  # Enable only once a nonempty particle set exists.
            max_vertices=cfg['isosurface_max_vertices'], max_triangles=cfg['isosurface_max_triangles'],
            max_subgrids=cfg['isosurface_max_subgrids'], grid_spacing=cfg['particle_spacing'])
        water = UsdShade.Material.Get(stage, material_path)
        shader = UsdShade.Shader.Define(stage, material_path + '/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.03, .3, .6))
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.12)
        water.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        UsdShade.MaterialBindingAPI.Apply(system.GetPrim()).Bind(water)
    UsdLux.DomeLight.Define(stage, '/World/Light').CreateIntensityAttr(1100.)
    camera = UsdGeom.Camera.Define(stage, '/World/Camera')
    camera.CreateClippingRangeAttr(Gf.Vec2f(.02, 100))
    camera.CreateFocalLengthAttr(32.)
    camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(-17, -18, 7), Gf.Vec3d(-10.5, -12, .7), Gf.Vec3d(0, 0, 1)).GetInverse())
    metadata = dict(robot_name=Path(cell['asset']).stem, robot_pose=robot_pose,
                    emitter_path=emitter_path, drain_bounds=drain_bounds, basin_center=center.tolist(),
                    basin_size=size.tolist(), robot_particle_filter=[str(p) for p in robot_filter], grates=grates,
                    config=cfg)
    layer.customLayerData = {'description': 'Drum wash station (generated by scene/drum_decon/nozzle_scene.py)',
                             'spray_config_json': json.dumps(metadata)}
    layer.Save()
    return output, metadata
