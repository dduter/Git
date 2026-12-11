"""
[Isaac Sim용] 드럼 여러 개를 배치하고, 일부를 무작위로 찌그러뜨리기 (정상 + 불량 섞기)

사용법
  1. 씬에 바닥이 있는지 확인 (없으면 Create > Physics > Ground Plane)
  2. CLI 또는 Window > Script Editor 열기 → 이 파일 내용을 붙여 넣고 Run (Ctrl+Enter)
     (다른 경로의 에셋 폴더를 쓰려면 환경변수 `TEAM_DRUM_DIR` 지정)
  3. 다시 Run 하면 기존 드럼(/World/Drums)을 지우고 새로 배치함

결과
  - /World/Drums/Drum_01 ~ 에 드럼 배치
  - 각 드럼에 정답 기록 (drum:defect = "dented" / "none")
  - isaacsim/scene/artifacts/ground_truth.csv 에 정답 목록 저장 (YOLO 결과 비교용)
"""
import importlib
import os
import sys

FOLDER = os.environ.get("TEAM_DRUM_DIR") or (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.abspath("isaacsim/scene/assets/drum_overpack_band")
)

COUNT = 10            # 드럼 개수
DEFECT_RATIO = 0.3    # 찌그러진 드럼 비율 (0.3 = 30%)
LOW_RATIO = 0.5       # 저준위 라벨 비율 (나머지는 중준위)
COLS = 5              # 한 줄에 놓을 드럼 수
SPACING = 0.9         # 드럼 사이 간격 (m)
ORIGIN = (0.0, 0.0, 0.0)   # 첫 드럼 위치 (m)
SEED = 0              # 같은 숫자면 매번 같은 결과. 바꾸면 다른 배치·다른 불량
OVERPACKS = 1         # 320L 오버팩 개수 (드럼 줄 왼쪽 -X 에 놓임, 0이면 안 놓음)
OVERPACK_LID = "side" # "none"(덮개 없음) / "side"(옆 바닥에 뒤집어 둠) / "on"(닫힘)

import omni.usd

asset = os.path.join(FOLDER, "assets_drums_packs.usd")
if not os.path.exists(asset):
    raise SystemExit(f"⚠ 파일이 없음: {asset}  → TEAM_DRUM_DIR 또는 실행 위치를 확인하세요")
if FOLDER not in sys.path:
    sys.path.insert(0, FOLDER)
import drum_dent
importlib.reload(drum_dent)

stage = omni.usd.get_context().get_stage()
truth = drum_dent.spawn_drums(stage, asset, parent="/World/Drums", count=COUNT,
                              defect_ratio=DEFECT_RATIO, low_ratio=LOW_RATIO,
                              cols=COLS, spacing=SPACING, origin=ORIGIN, seed=SEED)
if OVERPACKS > 0:
    drum_dent.spawn_overpacks(stage, asset, count=OVERPACKS, lid=OVERPACK_LID,
                              origin=(ORIGIN[0] - 1.3, ORIGIN[1], ORIGIN[2]))
artifacts_dir = os.path.normpath(os.path.join(FOLDER, "..", "..", "artifacts"))
os.makedirs(artifacts_dir, exist_ok=True)
csv_path = os.path.join(artifacts_dir, "ground_truth.csv")
drum_dent.save_truth_csv(truth, csv_path)

print(f"{'드럼':<22}{'일련번호':<14}{'라벨':<10}{'상태'}")
for t in truth:
    lab = "저준위" if t["label"] == "low" else "중준위"
    st = "찌그러짐" if t["defect"] == "dented" else "정상"
    print(f"{t['path']:<22}{t['serial']:<14}{lab:<10}{st}")
print(f"\n정상 {sum(t['defect'] == 'none' for t in truth)}개 / "
      f"찌그러짐 {sum(t['defect'] == 'dented' for t in truth)}개 — 정답 저장: {csv_path}")
