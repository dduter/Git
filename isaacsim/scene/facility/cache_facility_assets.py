#!/usr/bin/env python3
"""Cache NVIDIA facility assets and USD/UDIM dependencies using Isaac Python.

Run with the same PYTHONEXE and Isaac python.sh as launch/facility.sh.
Existing downloaded files are reused. NVIDIA files are kept byte-for-byte.
"""
from pathlib import Path
import re
import sys
from urllib.parse import urljoin

PACKAGE = Path(__file__).resolve().parents[1]
HOST = 'https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/'
ASSETS = [
    ('5.1', 'assets/props/nvidia_conveyor', 'Isaac/Props/Conveyors/ConveyorBelt_A06.usd'),
    ('6.0', 'assets/robots/nvidia_fanuc', 'Isaac/Robots/Fanuc/m900ib280/m900ib280.usd'),
    ('5.1', 'assets/robots/nvidia_kawasaki', 'Isaac/Robots/Kawasaki/RS080N/rs080n_onrobot_rg2.usd'),
    ('5.1', 'assets/robots/nvidia_forklift', 'Isaac/Robots/IsaacSim/ForkliftB/forklift_b.usd'),
    # facility_v2 surfaces: NVIDIA Base material library (OmniPBR presets with their textures).
    ('5.1', 'assets/materials/nvidia_base', 'NVIDIA/Materials/Base/Masonry/Concrete_Formed.mdl'),
    ('5.1', 'assets/materials/nvidia_base', 'NVIDIA/Materials/Base/Masonry/Concrete_Polished.mdl'),
    ('5.1', 'assets/materials/nvidia_base', 'NVIDIA/Materials/Base/Masonry/Concrete_Smooth.mdl'),
    ('5.1', 'assets/materials/nvidia_base', 'NVIDIA/Materials/Base/Metals/Steel_Stainless.mdl'),
    ('5.1', 'assets/materials/nvidia_base', 'NVIDIA/Materials/Base/Metals/Steel_Carbon.mdl'),
    ('5.1', 'assets/materials/nvidia_base', 'NVIDIA/Materials/Base/Miscellaneous/Paint_Satin.mdl'),
    # facility_v2 ceiling luminaire.
    ('5.1', 'assets/props/nvidia_warehouse', 'Isaac/Environments/Simple_Warehouse/Props/SM_LampCeilingA_04.usd'),
    # facility_v2 exhaust system: rectangular duct modules and ceiling exhaust units.
    ('5.1', 'assets/props/nvidia_office', 'Isaac/Environments/Office/Props/SM_AirShaft_1m.usd'),
    ('5.1', 'assets/props/nvidia_office', 'Isaac/Environments/Office/Props/SM_AirShaft_6m.usd'),
    ('5.1', 'assets/props/nvidia_office', 'Isaac/Environments/Office/Props/SM_AirShaft_corner.usd'),
    ('5.1', 'assets/props/nvidia_office', 'Isaac/Environments/Office/Props/SM_AirShaft_cross_1m.usd'),
    ('5.1', 'assets/props/nvidia_warehouse_modular',
     'NVIDIA/Assets/DigitalTwin/Assets/Warehouse/Modular/Warehouse_A/Warehouse_A01_CeilIngVentilation01_01.usd'),
    ('5.1', 'assets/props/nvidia_warehouse_modular',
     'NVIDIA/Assets/DigitalTwin/Assets/Warehouse/Modular/Warehouse_A/Warehouse_A01_CeilIngVentilation02_01.usd'),
]


def cache_assets():
    import omni.client
    from pxr import Sdf, UsdUtils
    # Some official files keep stale asset-path strings (not composition arcs) to files
    # that were never published. Those are reported, not fatal; a missing listed asset is.
    absent = []
    for version, folder, asset in ASSETS:
        visited = set()
        root = HOST + version + '/'
        target = PACKAGE / folder

        def fetch(url, listed=False):
            if url in visited:
                return
            visited.add(url)
            if not url.startswith(root):
                raise ValueError(f'Dependency outside NVIDIA asset root: {url}')
            if '<UDIM>' in url:
                directory, pattern = url.rsplit('/', 1)
                prefix, suffix = pattern.split('<UDIM>')
                status, entries = omni.client.list(directory + '/')
                tiles = [e.relative_path for e in entries
                         if e.relative_path.startswith(prefix) and e.relative_path.endswith(suffix)]
                if status != omni.client.Result.OK or not tiles:
                    raise RuntimeError(f'UDIM tiles unavailable: {url}')
                for tile in tiles:
                    fetch(directory + '/' + tile)
                return
            local = target / url[len(root):]
            if not local.is_file():
                status, _, data = omni.client.read_file(url)
                if status == omni.client.Result.ERROR_NOT_FOUND and not listed:
                    absent.append(url)
                    return
                if status != omni.client.Result.OK:
                    raise RuntimeError(f'Download failed ({status}): {url}')
                local.parent.mkdir(parents=True, exist_ok=True)
                local.write_bytes(memoryview(data))
                print('Cached', local, flush=True)
            if local.suffix in ('.usd', '.usda', '.usdc'):
                layer = Sdf.Layer.FindOrOpen(str(local))
                dependencies = []

                def collect(path):
                    # Library MDL modules such as OmniPBR.mdl ship with Isaac Sim.
                    if path and not (path.endswith('.mdl') and '/' not in path):
                        dependencies.append(path)
                    return path

                UsdUtils.ModifyAssetPaths(layer, collect)
                for dependency in dependencies:
                    fetch(urljoin(url, dependency))
            elif local.suffix == '.mdl':
                mdl = local.read_text()
                for dependency in re.findall(r'texture_2d\("([^"]+)"', mdl):
                    fetch(urljoin(url, dependency))
                # SimReady materials also import sibling MDL implementation modules.
                for module in re.findall(r'(?m)^\s*using\s+(\.{1,2}(?:::[A-Za-z_]\w*)+)\s+import', mdl):
                    fetch(urljoin(url, module.replace('::', '/') + '.mdl'))
        fetch(root + asset, listed=True)
    for url in absent:
        print('Not published upstream, skipped:', url, flush=True)
    print('All official facility assets cached.', flush=True)


if __name__ == '__main__':
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    failed = False
    try:
        cache_assets()
    except BaseException:
        import traceback
        traceback.print_exc()
        failed = True
    finally:
        app.close(skip_cleanup=False)
    sys.exit(1 if failed else 0)
