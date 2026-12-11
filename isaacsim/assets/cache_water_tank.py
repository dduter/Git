#!/usr/bin/env python3
"""Cache NVIDIA's original SimReady stainless IBC tank and its dependencies.

Uses the same PYTHONEXE/Isaac python.sh environment as launch/facility_v2.sh.
The vendor file bytes, material files and texture resolution are preserved.
"""
from pathlib import Path
import hashlib
import json
import sys

ASSETS_DIR = Path(__file__).resolve().parent
PACKAGE = ASSETS_DIR.parent
if str(ASSETS_DIR) not in sys.path:
    sys.path.insert(0, str(ASSETS_DIR))


def main():
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True})
    try:
        import cache_facility_assets as cache
        from pxr import Usd,UsdGeom
        root='https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/'
        folder='assets/props/nvidia_water_tank'
        relative='common_assets/props/stainlesssteelibctank_a01/stainlesssteelibctank_a01.usd'
        cache.HOST=root
        cache.ASSETS=[('simready_content',folder,relative)]
        cache.cache_assets()
        asset=PACKAGE/folder/relative
        stage=Usd.Stage.Open(str(asset))
        bounds=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(stage.GetDefaultPrim()).ComputeAlignedRange()
        metadata={'publisher':'NVIDIA','asset':'stainlesssteelibctank_a01',
                  'source_url':root+'simready_content/'+relative,
                  'catalog_url':root+'simready_content/asset_info.json',
                  'content_documentation':'https://docs.omniverse.nvidia.com/usd/latest/usd_content_samples/downloadable_packs.html',
                  'meters_per_unit':UsdGeom.GetStageMetersPerUnit(stage),
                  'up_axis':str(UsdGeom.GetStageUpAxis(stage)),
                  'native_bounds_m':[list(bounds.GetMin()),list(bounds.GetMax())],
                  'native_size_m':list(bounds.GetSize()),
                  'original_usd_sha256':hashlib.sha256(asset.read_bytes()).hexdigest(),
                  'files':{str(p.relative_to(PACKAGE/folder)):hashlib.sha256(p.read_bytes()).hexdigest()
                           for p in sorted((PACKAGE/folder).rglob('*')) if p.is_file() and p.name!='SOURCE.json'}}
        (PACKAGE/folder/'SOURCE.json').write_text(json.dumps(metadata,indent=2)+'\n')
        print('Native NVIDIA water tank cached:',metadata['native_size_m'],'metres',flush=True)
    except BaseException:
        import traceback
        traceback.print_exc()
        raise
    finally:app.close()


if __name__=='__main__':main()
