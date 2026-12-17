"""순찰 노드와 동일한 시설 모델에서 오프라인 재생용 관계를 생성합니다."""
import json

import yaml

from nuclear_fleet_nav.pallet_inspection import build_viewpoints


def load_catalog(zones_path, specs_path, visibility_path=None):
    zones = yaml.safe_load(zones_path.read_text())
    specs = yaml.safe_load(specs_path.read_text())
    views = {}
    for view in build_viewpoints(zones):
        views[view.vid] = {
            "zone": view.zone,
            "pallet": f"{view.zone}{view.slot_index + 1}",
            "side": view.side,
            "drums": {d.serial: d.tier for d in view.drums},
        }
    if visibility_path:
        extra = json.loads(visibility_path.read_text())
        for vid, serials in extra.items():
            view = views[vid]
            registered = {s for v in views.values() if v["pallet"] == view["pallet"]
                          for s in v["drums"]}
            if not isinstance(serials, list) or not set(serials) <= registered:
                raise ValueError(f"{vid}: 같은 팔레트에 등록된 드럼 ID 목록이 필요합니다")
            view["also_visible"] = sorted(set(serials))
    return {
        "views": views,
        "airlock": zones["enclosures"]["patrol_airlock"],
        "airlock_gates": {k: v for k, v in zones["gates"].items() if "patrol_airlock" in k},
        "radiation_policy": specs["radiation_policy"],
    }
