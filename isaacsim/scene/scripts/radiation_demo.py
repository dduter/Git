#!/usr/bin/env python3
"""Movable USD drum + scalar field, with an illustrative expanding reveal.

Run: bash launch/radiation.sh [--mode points|debug] [--record artifacts/radiation.gif]
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['points', 'debug'], default='points')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=0)
    parser.add_argument('--record', type=Path)
    parser.add_argument('--move-demo', action='store_true', help='Animate the drum to demonstrate field following')
    parser.add_argument('--check-follow', action='store_true', help='Run field and USD tracking regression tests in Kit')
    parser.add_argument('--config', type=Path, default=PACKAGE / 'config/radiation.yaml')
    args, kit_args = parser.parse_known_args()
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('--seconds must be finite and nonnegative')
    if (args.headless or args.record) and args.seconds <= 0:
        parser.error('--headless and --record require --seconds > 0')
    sys.argv = [sys.argv[0]] + kit_args
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless, 'width': 1000, 'height': 760, 'fast_shutdown': True,
                         'extra_args': ['--/app/audio/enabled=false']})
    draw = None
    try:
        import numpy as np
        import yaml
        import omni.usd
        from pxr import Gf, Usd, UsdGeom, UsdLux, UsdShade, UsdPhysics
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.utils.viewports import set_camera_view
        from runtime.radiation_field import evaluate, color_bins, sample_grid
        from runtime.radiation_sources import source_center

        if args.check_follow:
            import unittest
            suite = unittest.defaultTestLoader.discover(str(PACKAGE / 'tests'), pattern='test_radiation*.py')
            if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
                raise AssertionError('Radiation regression checks failed')

        cfg = yaml.safe_load(args.config.read_text())
        for key in ('strength_at_1m', 'min_radius', 'radius', 'spacing', 'spread_speed',
                    'update_hz', 'point_radius'):
            if not math.isfinite(cfg[key]) or cfg[key] <= 0:
                raise ValueError(f'{key} must be finite and positive')
        if not math.isfinite(cfg['hold_seconds']) or cfg['hold_seconds'] < 0:
            raise ValueError('hold_seconds must be finite and nonnegative')
        asset = PACKAGE / cfg['asset']
        if not asset.is_file():
            raise FileNotFoundError(asset)
        enable_extension('isaacsim.util.debug_draw')
        from isaacsim.util.debug_draw import _debug_draw
        draw = _debug_draw.acquire_debug_draw_interface()
        context = omni.usd.get_context()
        context.new_stage()
        stage = context.get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        root = UsdGeom.Xform.Define(stage, '/World')
        stage.SetDefaultPrim(root.GetPrim())
        drum = UsdGeom.Xform.Define(stage, '/World/Drum200L')
        drum.GetPrim().GetReferences().AddReference(str(asset))
        drum_position = drum.AddTranslateOp()
        drum_position.Set(Gf.Vec3d(0, 0, 0))
        source_mesh_path = (
            '/World/Drum200L/Visual/Shell'
            if stage.GetPrimAtPath('/World/Drum200L/Visual/Shell').IsValid()
            else '/World/Drum200L/geom'
        )
        source_center(stage, source_mesh_path, cfg['center_local'])
        # Editable USD demo: viewport transforms are supported; no PhysX stepping.
        for prim in Usd.PrimRange(drum.GetPrim()):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
        floor = UsdGeom.Cube.Define(stage, '/World/Floor')
        floor.CreateSizeAttr(1)
        floor.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.055))
        floor.AddScaleOp().Set(Gf.Vec3f(9, 9, 0.1))
        floor.CreateDisplayColorAttr([(0.09, 0.10, 0.12)])
        light = UsdLux.DomeLight.Define(stage, '/World/Light')
        light.CreateIntensityAttr(900)

        offsets = sample_grid(cfg['radius'], cfg['spacing'])
        _, palette = color_bins(np.array([1.]), cfg['color_min'], cfg['color_max'])
        instancer = UsdGeom.PointInstancer.Define(stage, '/World/Radiation/Points')
        prototypes = []
        for i, color in enumerate(palette):
            path = f'/World/Radiation/Points/Prototypes/P{i:02d}'
            sphere = UsdGeom.Sphere.Define(stage, path)
            sphere.CreateRadiusAttr(cfg['point_radius'])
            mat = UsdShade.Material.Define(stage, f'/World/Radiation/Looks/M{i:02d}')
            shader = UsdShade.Shader.Define(stage, str(mat.GetPath()) + '/Shader')
            shader.CreateIdAttr('UsdPreviewSurface')
            from pxr import Sdf
            shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(color * 0.15)))
            shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(color * 0.8)))
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.7)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
            UsdShade.MaterialBindingAPI.Apply(sphere.GetPrim()).Bind(mat)
            prototypes.append(sphere.GetPath())
        instancer.CreatePrototypesRel().SetTargets(prototypes)
        instancer.CreatePositionsAttr([])
        instancer.CreateProtoIndicesAttr([])
        positions_attr = instancer.GetPositionsAttr()
        indices_attr = instancer.GetProtoIndicesAttr()
        camera_path = '/World/PreviewCamera'
        camera_prim = UsdGeom.Camera.Define(stage, camera_path)
        camera_prim.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100))
        camera_prim.CreateFocalLengthAttr(24)
        set_camera_view(eye=[5.6, -6.4, 4.2], target=[0, 0, 0.65], camera_prim_path=camera_path)
        if not args.headless:
            from omni.kit.viewport.utility import get_active_viewport
            get_active_viewport().set_active_camera(camera_path)

        state = {'mode': args.mode, 'animate': not args.move_demo, 'paused': False,
                 'time': 0., 'slice': False, 'move': args.move_demo}
        label = None
        window = None
        if not args.headless:
            import omni.ui as ui
            window = ui.Window('Radiation field demo', width=440, height=390)
            def change(key, value):
                state[key] = value
            def nudge(dx):
                state['move'] = False
                position = drum_position.Get()
                drum_position.Set(position + Gf.Vec3d(dx, 0, 0))
            with window.frame:
                with ui.VStack(spacing=6):
                    ui.Label('Relative intensity | log color: cyan -> yellow -> red')
                    ui.Label('Expanding reveal is illustrative, not radiation travel.')
                    with ui.HStack():
                        ui.Button('PointInstancer', clicked_fn=lambda: change('mode', 'points'))
                        ui.Button('DebugDraw', clicked_fn=lambda: change('mode', 'debug'))
                    with ui.HStack():
                        ui.Button('Spread', clicked_fn=lambda: change('animate', True))
                        ui.Button('Full field', clicked_fn=lambda: change('animate', False))
                    with ui.HStack():
                        ui.Button('Pause / resume', clicked_fn=lambda: change('paused', not state['paused']))
                        ui.Button('Restart', clicked_fn=lambda: change('time', 0.))
                    with ui.HStack():
                        ui.Button('3D', clicked_fn=lambda: change('slice', False))
                        ui.Button('Horizontal slice', clicked_fn=lambda: change('slice', True))
                    with ui.HStack():
                        ui.Button('Drum -X 0.5m', clicked_fn=lambda: nudge(-0.5))
                        ui.Button('Drum +X 0.5m', clicked_fn=lambda: nudge(0.5))
                    with ui.HStack():
                        ui.Button('Select drum', clicked_fn=lambda: context.get_selection().set_selected_prim_paths(
                            ['/World/Drum200L'], True))
                        ui.Button('Move demo on/off', clicked_fn=lambda: change('move', not state['move']))
                    ui.Label('Move Drum200L or its geom with the viewport move tool (W).')
                    label = ui.Label('', word_wrap=True)
                    ui.Label('Color range: %.2f .. %.1f (relative units)' % (cfg['color_min'], cfg['color_max']))

        camera = None
        frames = []
        if args.record:
            import omni.replicator.core as rep
            product = rep.create.render_product(camera_path, (800, 600))
            camera = rep.AnnotatorRegistry.get_annotator('rgb')
            camera.attach([product])
        for _ in range(45):
            app.update()
        elapsed = 0.
        dt = 1. / cfg['update_hz']
        cycle = cfg['radius'] / cfg['spread_speed'] + cfg['hold_seconds']
        updates = 0
        first_center = None
        max_displacement = 0.
        while app.is_running() and (args.seconds <= 0 or elapsed < args.seconds):
            started = time.perf_counter()
            if state['move'] and not state['paused']:
                drum_position.Set(Gf.Vec3d(1.25 * math.sin(state['time'] * 1.5), 0, 0))
            center = source_center(stage, source_mesh_path, cfg['center_local'])
            if first_center is None:
                first_center = center.copy()
            max_displacement = max(max_displacement, float(np.linalg.norm(center - first_center)))
            points = offsets + center
            radius = min((state['time'] % cycle) * cfg['spread_speed'], cfg['radius'])
            mask = (points[:, 2] > 0.07)
            if state['animate']:
                mask &= np.linalg.norm(offsets, axis=1) <= radius
            if state['slice']:
                mask &= np.abs(offsets[:, 2]) <= cfg['spacing'] * 0.51
            visible = points[mask]
            values = evaluate(visible, [center], [cfg['strength_at_1m']],
                              background=cfg['background'], min_radius=cfg['min_radius'])
            bins, palette = color_bins(values, cfg['color_min'], cfg['color_max'])
            draw.clear_points()
            instancer.GetVisibilityAttr().Set('inherited' if state['mode'] == 'points' else 'invisible')
            if state['mode'] == 'points':
                positions_attr.Set([Gf.Vec3f(*p) for p in visible])
                indices_attr.Set(bins.tolist())
                if args.move_demo:
                    # Read back the actual authored renderer positions, not only the model arrays.
                    np.testing.assert_allclose(np.asarray(positions_attr.Get()).reshape(-1, 3),
                                               offsets[mask] + center, atol=1e-6)
            elif len(visible):
                colors = np.column_stack((palette[bins], np.ones(len(bins))))
                draw.draw_points(visible.tolist(), colors.tolist(), [5.] * len(visible))
            if label:
                label.text = '%s | radius %.2f m | %d samples\nSource center: %.2f, %.2f, %.3f' % (
                    state['mode'], radius if state['animate'] else cfg['radius'], len(visible), *center)
            # Render several frames per field update for camera convergence.
            for _ in range(3):
                app.update()
            if camera:
                rep.orchestrator.step(rt_subframes=2, pause_timeline=True)
                rgba = camera.get_data()
                if rgba is not None and rgba.size:
                    from PIL import Image
                    frames.append(Image.fromarray(rgba[:, :, :3].astype(np.uint8)))
            if not state['paused']:
                state['time'] += dt
            elapsed += dt
            updates += 1
            if not args.headless and not args.record:
                time.sleep(max(0., dt - (time.perf_counter() - started)))
        if args.move_demo:
            if args.seconds >= 1 and max_displacement < 0.5:
                raise AssertionError('Movement demo did not move the source')
            print(f'Follow check passed: {updates} updates, source displacement {max_displacement:.3f}m')
        if args.record:
            if not frames:
                raise RuntimeError('Camera returned no frames')
            args.record.parent.mkdir(parents=True, exist_ok=True)
            frames[0].save(args.record, save_all=True, append_images=frames[1:],
                           duration=round(dt * 1000), loop=0)
            frames[-1].save(args.record.with_suffix('.png'))
            print(f'Saved {len(frames)} frames: {args.record.resolve()}')
    except BaseException:
        # Kit fast shutdown can exit before Python prints an uncaught exception.
        import traceback
        traceback.print_exc()
        raise
    finally:
        if draw is not None:
            draw.clear_points()
        app.close()


if __name__ == '__main__':
    main()
