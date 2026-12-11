"""
[Isaac Sim용] 선택한 드럼을 찌그러뜨리거나 원래대로 되돌리기

사용법
  1. 씬에 assets_drums_packs.usd 드럼을 넣고, Stage 창에서 드럼을 선택 (여러 개 선택 가능)
  2. Window > Script Editor 열기 → 이 파일 내용을 전부 붙여 넣기
  3. 아래 ACTION 을 "dent"(찌그러뜨리기) 또는 "reset"(되돌리기)로 정하고 Run (Ctrl+Enter)

drum_dent.py 는 assets_drums_packs.usd 와 같은 폴더에 있어야 함 (경로는 자동으로 찾음)
"""
ACTION = "dent"      # "dent" 또는 "reset"
SEED = None          # 숫자를 넣으면 항상 같은 모양 (예: 3), None이면 매번 다른 모양

import importlib
import os
import sys

import omni.usd

stage = omni.usd.get_context().get_stage()
selected = omni.usd.get_context().get_selection().get_selected_prim_paths()
if not selected:
    print("⚠ Stage 창에서 드럼을 먼저 선택하세요")


def asset_folder(prim):
    """드럼이 불러온 assets_drums_packs.usd 파일의 폴더를 찾음"""
    for spec in prim.GetPrimStack():
        ident = spec.layer.realPath or spec.layer.identifier
        if ident.endswith("assets_drums_packs.usd"):
            return os.path.dirname(ident)
    return None


done = 0
for sel in selected:
    prim = stage.GetPrimAtPath(sel)
    # 드럼 맨 위 찾기 (라벨이나 몸통을 선택했어도 됨)
    p = prim
    while p and p.IsValid() and not p.IsPseudoRoot() and not p.GetCustomDataByKey("drum"):
        p = p.GetParent()
    if not p or p.IsPseudoRoot():
        print(f"⚠ 드럼이 아님: {sel}")
        continue
    folder = asset_folder(p)
    if folder is None:
        print(f"⚠ assets_drums_packs.usd 경로를 찾을 수 없음: {sel}")
        continue
    if folder not in sys.path:
        sys.path.insert(0, folder)
    import drum_dent
    importlib.reload(drum_dent)

    path = p.GetPath().pathString
    if ACTION == "dent":
        dents = drum_dent.dent_drum(stage, path, seed=SEED)
        print(f"✔ {path}: 찌그러짐 {len(dents)}개 (최대 깊이 {max(d[4] for d in dents) * 100:.1f} cm)")
    else:
        drum_dent.reset_drum(stage, path)
        print(f"✔ {path}: 원래 모양으로 되돌림")
    done += 1

print(f"완료: {done}개")
