"""모은 영상으로 외형 검사의 기준을 만듭니다 (모델용 venv 에서 실행).

    isaacsim/scene/intake_inspection/models.sh -m intake_inspection.inspection_fit [--models anomalydino,subspacead,cfm]

입력: artifacts/intake_inspection/calibration/ (intake_line.sh --calibrate 가 라인을 돌려 모은 영상과 정답)
출력: models/weights/inspection/ (Git 제외)
  masks.npz              장면마다 드럼이 차지하는 영역 (정상 드럼의 깊이 영상 - 빈 벨트의 깊이 영상)
  <모델>/<장면>.pt        정상 드럼으로 만든 기준
  calibration.json       장면 · 모델별 임계값과, 파손 드럼을 얼마나 잡았는지

정상 드럼을 둘로 나눕니다. 한쪽으로 기준을 만들고, 다른 쪽의 점수로 임계값을 정합니다. 파손 드럼은 기준에도 임계값에도
쓰지 않고, 그 임계값으로 얼마나 잡히는지만 봅니다. 드럼 하나의 판정은 장면 중 하나라도 임계값을 넘으면 파손입니다.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from drum_vision import depth_shape

from . import inspection as ins


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", type=Path, default=ins.CALIBRATION_DIR, help="모은 영상 폴더")
    ap.add_argument("--out", type=Path, default=ins.WEIGHTS_DIR, help="기준을 저장할 폴더")
    ap.add_argument("--models", "--model", dest="models", default=",".join(ins.MODELS), help="쉼표로 나눈 모델 이름 (기본: 전부)")
    ap.add_argument("--no-label", action="store_true", help="모은 라벨 장면을 판독기로 읽어 보는 것을 건너뜁니다")
    return ap.parse_args()


def load_captures(data: Path):
    path = data / "captures.jsonl"
    if not path.is_file():
        raise FileNotFoundError(f"모은 영상이 없습니다: {path}\n  intake_line.sh --calibrate 로 먼저 모으세요.")
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    drums = defaultdict(dict)
    for row in rows:
        drums[row["drum"]][row["shot"]] = row
    return dict(sorted(drums.items()))


def split_normals(indices, holdout_ratio: float):
    """정상 드럼 번호를 (기준용, 임계값용)으로 나눕니다. 번호 순서대로 고르게 섞이도록 일정 간격으로 뽑습니다."""
    indices = sorted(indices)
    n_hold = max(3, int(round(len(indices) * holdout_ratio)))
    if len(indices) - n_hold < 3:
        raise ValueError(f"정상 드럼이 {len(indices)} 개뿐이라 기준과 임계값을 나눌 수 없습니다 (8 개 이상 필요)")
    picks = set(np.linspace(0, len(indices) - 1, n_hold).round().astype(int).tolist())
    hold = [v for i, v in enumerate(indices) if i in picks]
    return [v for v in indices if v not in hold], hold


def world_azimuth(row) -> float:
    """파손이 향하는 월드 방위 (도). 드럼 좌표의 방위 + 올릴 때의 드럼 방향."""
    return round((row["damage_face_deg"] + row["drum_yaw_deg"]) % 360.0, 1)


def overlay(rgb, amap, limit):
    import cv2

    heat = cv2.applyColorMap(np.uint8(255 * np.clip(amap / max(limit, 1e-12), 0, 1)), cv2.COLORMAP_JET)
    return cv2.addWeighted(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), 0.55, heat, 0.45, 0)


def read_label_shots(plan, data: Path, drums) -> dict:
    """모은 라벨 장면(움직이는 드럼)을 판독기로 읽어 봅니다."""
    import cv2

    from drum_vision import label_reader as LR          # 라벨 판독기 (ros2_ws/src/drum_vision, 기준 그림은 드럼 에셋 폴더)

    templates = LR.Templates(str(ins.LABEL_TEXTURES))
    db = LR.load_db(str(data / "manifest.csv"))
    rows, per_drum = [], {}
    for index, shots in drums.items():
        readings = []
        for shot in plan.label_shots:
            row = shots.get(shot.name)
            if row is None:
                continue
            start = time.perf_counter()
            results = LR.read_labels(cv2.imread(row["rgb"]), templates, db)
            ms = (time.perf_counter() - start) * 1000.0
            best = max(results, key=lambda r: r["label_px"]) if results else None
            reading = dict(ok=True, found=best is not None, shot=shot.name, status=None if best is None else best["status"],
                           kind=None if best is None else best["kind"], serial=None if best is None else best["serial"])
            readings.append(reading)
            rows.append(dict(drum=index, shot=shot.name, damage=row["damage"], ms=round(ms, 1), **{
                k: reading[k] for k in ("found", "status", "kind", "serial")},
                correct=bool(best and best["status"] == "PASS" and best["kind"] == row["label"] and best["serial"] == row["serial"]),
                wrong=bool(best and ((best["kind"] in ("intermediate", "low") and best["kind"] != row["label"])
                                     or (best["serial"] not in (None, row["serial"]))))))
        chosen = ins.best_label(readings)
        truth = next(iter(shots.values()))
        per_drum[index] = dict(damage=truth["damage"], status=None if chosen is None else chosen["status"],
                               correct=bool(chosen and chosen["status"] == "PASS" and chosen["kind"] == truth["label"]
                                            and chosen["serial"] == truth["serial"]))
    by_shot = {}
    for shot in plan.label_shots:
        items = [r for r in rows if r["shot"] == shot.name]
        by_shot[shot.name] = dict(images=len(items), found=sum(r["found"] for r in items), correct=sum(r["correct"] for r in items),
                                  wrong=sum(r["wrong"] for r in items), mean_ms=round(float(np.mean([r["ms"] for r in items])), 1) if items else None)
    normal = [d for d in per_drum.values() if d["damage"] is None]
    damaged = [d for d in per_drum.values() if d["damage"] is not None]
    return dict(zxing=LR.zxingcpp is not None, by_shot=by_shot,
                drums=dict(normal=len(normal), normal_correct=sum(d["correct"] for d in normal),
                           damaged=len(damaged), damaged_correct=sum(d["correct"] for d in damaged)),
                not_read=[i for i, d in per_drum.items() if not d["correct"]])


def main():
    args = parse_args()
    import cv2
    import torch

    from .inspection_models import ModelBank, read_rgb

    models = [m.strip() for m in args.models.split(",") if m.strip()]
    plan = ins.load_plan(models=models)
    drums = load_captures(args.data)
    names = [v.name for v in plan.views]
    complete = {i: s for i, s in drums.items() if all(n in s for n in names)}
    stained = lambda i: bool(complete[i][names[0]].get("contaminated"))
    normal = [i for i, s in complete.items() if s[names[0]]["damage"] is None and not stained(i)]     # 기준은 파손도 오염도 없는 드럼
    contaminated = [i for i, s in complete.items() if s[names[0]]["damage"] is None and stained(i)]   # 오염만
    damaged = [i for i, s in complete.items() if s[names[0]]["damage"] is not None]                   # 파손 (오염이 같이 있는 것 포함)
    others = contaminated + damaged
    train, hold = split_normals(normal, float(plan.calibration["holdout_ratio"]))
    print(f"드럼 {len(complete)} 개 (정상 {len(normal)}: 기준 {len(train)} + 임계값 {len(hold)}, 오염만 {len(contaminated)}, "
          f"파손 {len(damaged)}), 장면 {names}", flush=True)
    if plan.shape_enabled and not contaminated:
        print("경고: 모은 영상에 오염 드럼이 없어 오염 판정을 확인할 수 없습니다 (inspection.yaml 의 calibration.contamination_probability)", flush=True)

    # 장면마다 잘라 낸 영상과 드럼 영역
    crops, masks = {}, {}
    for view in plan.views:
        crops[view.name] = {i: (ins.crop(view, read_rgb(s[view.name]["rgb"])), np.load(s[view.name]["depth"]))
                            for i, s in complete.items()}
        background = args.data / f"background_{view.camera}_depth.npy"
        if background.is_file():
            masks[view.name] = ins.depth_mask(plan, [crops[view.name][i][1] for i in normal], ins.crop(view, np.load(background)))
        else:
            print(f"경고: {background.name} 이 없어 {view.name} 은 계산한 외곽선을 드럼 영역으로 씁니다", flush=True)
            masks[view.name] = ins.outline_mask(view, plan.mask_grow_px + 20)
        box = view.box
        touching = masks[view.name][0].any() and box[1] > 0 or masks[view.name][:, 0].any() and box[0] > 0
        print(f"  {view.name}: 영역 {box}, 드럼이 차지하는 비율 {masks[view.name].mean():.0%}"
              + ("  (드럼 영역이 잘라 낸 영역의 가장자리에 닿음: crop_margin_px 를 늘리세요)" if touching else ""), flush=True)
    args.out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.out / "masks.npz", **masks)
    for view in plan.views:                                      # 드럼 영역을 눈으로 볼 수 있게
        rgb = crops[view.name][train[0]][0]
        shown = cv2.cvtColor(np.where(masks[view.name][..., None], rgb, rgb // 4), cv2.COLOR_RGB2BGR)
        cv2.imwrite(str(args.data / f"mask_{view.name}.jpg"), shown)

    bank = ModelBank(plan, masks, args.out)
    signature = hashlib.sha256((args.data / "captures.jsonl").read_bytes()).hexdigest()[:16]
    noise_file = args.data / "sensor_noise.json"                 # 모을 때의 센서 잡음 설정 (없으면 잡음 없이 모은 것)
    sensor_noise = json.loads(noise_file.read_text(encoding="utf-8")) if noise_file.is_file() else dict(enabled=False)
    report = dict(created=time.strftime("%Y-%m-%d %H:%M:%S"), data=str(args.data), data_signature=signature, sensor_noise=sensor_noise,
                  drums=len(complete), normal_train=train,
                  normal_holdout=hold, contaminated=contaminated, damaged=damaged, views={v.name: dict(camera=v.camera, upstream=v.upstream, box=list(v.box)) for v in plan.views},
                  threshold_rule=dict(sigma=plan.threshold_sigma, max_ratio=plan.threshold_max_ratio), models={})
    flags = {m: {} for m in models}                              # 모델 -> 드럼 -> 장면 -> 이상 여부
    for model in models:
        report["models"][model] = dict(views={})
        tiles = []
        for view in plan.views:
            data = crops[view.name]
            start = time.perf_counter()
            bank.fit(model, view, [data[i] for i in train])
            fit_s = time.perf_counter() - start
            bank.save(model, view)
            hold_scores = [bank.score(model, view, *data[i]).score for i in hold]
            limit = ins.threshold(plan, hold_scores)
            if torch.cuda.is_available():
                torch.cuda.synchronize()
            start = time.perf_counter()
            results = {i: bank.score(model, view, *data[i]) for i in others}
            if torch.cuda.is_available():
                torch.cuda.synchronize()
            ms = (time.perf_counter() - start) * 1000.0 / max(len(others), 1)
            for i in hold:
                flags[model].setdefault(i, {})[view.name] = False
            for i, result in results.items():
                flags[model].setdefault(i, {})[view.name] = bool(result.score > limit)
            scores = np.array([results[i].score for i in damaged])
            stains = np.array([results[i].score for i in contaminated])
            report["models"][model]["views"][view.name] = dict(
                threshold=limit, holdout_mean=float(np.mean(hold_scores)), holdout_std=float(np.std(hold_scores)),
                holdout_max=float(np.max(hold_scores)), damaged_over=int((scores > limit).sum()), damaged=len(damaged),
                damaged_median_ratio=float(np.median(scores) / limit) if len(scores) else None,
                contaminated_over=int((stains > limit).sum()), contaminated=len(contaminated),
                fit_s=round(fit_s, 2), ms_per_image=round(ms, 1))
            print(f"  {model:11s} {view.name:13s} 임계값 {limit:.4g} (정상 {np.mean(hold_scores):.4g} ± {np.std(hold_scores):.2g}, "
                  f"최대 {np.max(hold_scores):.4g})  파손 {int((scores > limit).sum())}/{len(damaged)}, "
                  f"오염만 {int((stains > limit).sum())}/{len(contaminated)} 초과  {ms:.0f} ms/장", flush=True)
            for i in damaged[:8]:                                # 이상 맵 모음 그림용
                tile = cv2.resize(overlay(data[i][0], results[i].map, 2.0 * float(np.max(results[i].map)) or 1.0), (200, 300))
                text = f"{complete[i][view.name]['damage']} {'HIT' if results[i].score > limit else 'miss'}"
                cv2.rectangle(tile, (0, 0), (200, 16), (0, 0, 0), -1)
                cv2.putText(tile, text, (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
                tiles.append(tile)
        if tiles:
            rows_ = [np.hstack(tiles[k:k + 8]) for k in range(0, len(tiles), 8)]
            cv2.imwrite(str(args.data / f"fit_{model}.jpg"), np.vstack(rows_), [cv2.IMWRITE_JPEG_QUALITY, 85])
        # 드럼 단위: 장면 중 하나라도 넘으면 파손
        caught = {i: any(flags[model][i].values()) for i in damaged}
        by_kind = defaultdict(lambda: [0, 0])
        for i in damaged:
            kind = complete[i][names[0]]["damage"]
            by_kind[kind][0] += caught[i]
            by_kind[kind][1] += 1
        missed = [dict(drum=i, damage=complete[i][names[0]]["damage"], azimuth_deg=world_azimuth(complete[i][names[0]]))
                  for i in damaged if not caught[i]]
        report["models"][model].update(caught=sum(caught.values()), damaged=len(damaged),
                                       by_kind={k: dict(caught=v[0], total=v[1]) for k, v in sorted(by_kind.items())}, missed=missed)
        report["models"][model].update(contaminated_flagged=sum(any(flags[model][i].values()) for i in contaminated),
                                       contaminated=len(contaminated))
        print(f"  {model}: (색 영상) 파손 드럼 {sum(caught.values())}/{len(damaged)}, 오염만 드럼 "
              f"{report['models'][model]['contaminated_flagged']}/{len(contaminated)} 을 이상으로 봄  "
              + ", ".join(f"{k} {v[0]}/{v[1]}" for k, v in sorted(by_kind.items())), flush=True)
        for m in missed:
            print(f"      놓침 #{m['drum']} {m['damage']} (파손 방위 {m['azimuth_deg']:.0f} 도)", flush=True)

    # ---- 형상 채널: 깊이 그림으로 파손과 겉면 오염을 가릅니다 ------------------------------------------
    kind = plan.shape_options["model"]
    if plan.shape_enabled and kind not in models:
        print(f"  형상 채널({kind})은 건너뜁니다: 이번에 만드는 모델에 {kind} 가 없습니다", flush=True)
    if plan.shape_enabled and kind in models:
        SHAPE = plan.shape_name
        options = plan.shape_options
        shape = dict(options=dict(options), views={})
        shape_flags = {i: {} for i in hold + others}
        tiles = []
        # 간격 임계값 (shape_model.threshold: gap): 오염만 드럼 (형상은 정상) 과 파손 드럼을 반씩 나눠, 한쪽 (tune) 으로 임계값을
        # 정하고 다른 쪽 (test) 으로 확인합니다. 정상 쪽 = 임계값용 정상 + 오염만 tune, 파손 쪽 = 파손 tune.
        gap = options["threshold"] == "gap"
        stain_tune, damaged_tune = (contaminated[::2], damaged[::2]) if gap else ([], [])
        if gap:
            shape.update(contaminated_tune=stain_tune, damaged_tune=damaged_tune)
        for view in plan.views:
            data = crops[view.name]
            bank.depth_ranges[view.name] = ins.depth_range(plan, [data[i][1] for i in train], masks[view.name])
            start = time.perf_counter()
            bank.fit_shape(view, [data[i][1] for i in train])
            fit_s = time.perf_counter() - start
            bank.save(SHAPE, view)
            hold_scores = [bank.score_shape(view, data[i][1]).score for i in hold]
            limit = ins.threshold(plan, hold_scores)
            results = {i: bank.score_shape(view, data[i][1]) for i in others}
            rule = dict(rule="holdout")
            if gap:
                found, info = depth_shape.gap_threshold(
                    hold_scores + [results[i].score for i in stain_tune], [results[i].score for i in damaged_tune],
                    position=float(options["gap_position"]), damaged_quantile=float(options["gap_damaged_quantile"]))
                rule = dict(rule="gap" if found is not None else "holdout (간격 없음)", holdout_threshold=limit, **info)
                if found is None:
                    print(f"  경고: {view.name} 은 정상 최댓값 {info['normal_max']:.4g} >= 파손 하위 {info['damaged_low']:.4g} 라 "
                          f"간격 임계값을 쓸 수 없어 정상 점수 규칙을 씁니다", flush=True)
                else:
                    limit = found
            for i in hold:
                shape_flags[i][view.name] = False
            for i, result in results.items():
                shape_flags[i][view.name] = bool(result.score > limit)
            over = lambda group: int(sum(results[i].score > limit for i in group))
            lo, hi = bank.depth_ranges[view.name]
            shape["views"][view.name] = dict(
                threshold=limit, depth_range=[lo, hi], holdout_mean=float(np.mean(hold_scores)), holdout_max=float(np.max(hold_scores)),
                damaged_over=over(damaged), damaged=len(damaged), contaminated_over=over(contaminated), contaminated=len(contaminated),
                contaminated_max_ratio=float(max((results[i].score for i in contaminated), default=0.0) / limit), fit_s=round(fit_s, 2),
                threshold_rule=rule)
            if gap:                                              # 임계값을 정하는 데 쓰지 않은 반쪽으로 확인
                test_d = [i for i in damaged if i not in damaged_tune]
                test_s = [i for i in contaminated if i not in stain_tune]
                shape["views"][view.name].update(damaged_test_over=over(test_d), damaged_test=len(test_d),
                                                 contaminated_test_over=over(test_s), contaminated_test=len(test_s))
                print(f"      간격 임계값: 정상 최대 {rule['normal_max']:.4g}, 파손 하위 {rule['damaged_low']:.4g} "
                      f"(간격 {rule['gap_ratio'] or 0:.1f} 배), 시험 반쪽: 파손 {over(test_d)}/{len(test_d)}, "
                      f"오염만 {over(test_s)}/{len(test_s)} 초과", flush=True)
            print(f"  형상 채널({kind}) {view.name:13s} 임계값 {limit:.4g} (정상 최대 {np.max(hold_scores):.4g}), 깊이 {lo:.2f} ~ {hi:.2f} m  "
                  f"파손 {over(damaged)}/{len(damaged)}, 오염만 {over(contaminated)}/{len(contaminated)} 초과", flush=True)
            for i in (contaminated[:4] + damaged[:4]):
                tile = cv2.resize(overlay(bank.shape_image(view, data[i][1]), results[i].map, 2.0 * float(np.max(results[i].map)) or 1.0), (200, 300))
                text = f"{complete[i][view.name]['damage'] or 'stain'} {'SHAPE' if results[i].score > limit else 'flat'}"
                cv2.rectangle(tile, (0, 0), (200, 16), (0, 0, 0), -1)
                cv2.putText(tile, text, (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
                tiles.append(tile)
        if tiles:
            cv2.imwrite(str(args.data / f"fit_{SHAPE}.jpg"), np.vstack([np.hstack(tiles[k:k + 8]) for k in range(0, len(tiles), 8)]),
                        [cv2.IMWRITE_JPEG_QUALITY, 85])
        # 드럼 단위 판정: 이번에 만든 색 영상 모델들 + 형상 채널 (실행 때와 같은 규칙, ins.judge)
        verdicts = {i: ins.judge(plan, {n: {m: flags[m][i][n] for m in models} for n in names}, shape_flags[i]) for i in others}
        called = lambda i: "damaged" if verdicts[i]["damaged"] else "contaminated" if verdicts[i]["contaminated"] else "normal"
        table = {truth: {c: [i for i in group if called(i) == c] for c in ("normal", "contaminated", "damaged")}
                 for truth, group in (("contaminated", contaminated), ("damaged", damaged))}
        shape["judged_with"] = list(models)
        shape["contaminated"] = {c: v for c, v in table["contaminated"].items()}
        shape["damaged"] = {c: v for c, v in table["damaged"].items()}
        report["shape"] = {kind: shape}
        t = table
        print(f"  판정 (형상 + 색 영상 {', '.join(models)}): 오염만 드럼 {len(contaminated)} 개 -> 오염 {len(t['contaminated']['contaminated'])}, "
              f"파손 {len(t['contaminated']['damaged'])}, 정상 {len(t['contaminated']['normal'])} | 파손 드럼 {len(damaged)} 개 -> "
              f"파손 {len(t['damaged']['damaged'])}, 오염 {len(t['damaged']['contaminated'])}, 정상 {len(t['damaged']['normal'])}", flush=True)
        for truth, wrong in (("contaminated", ("damaged", "normal")), ("damaged", ("contaminated", "normal"))):
            for c in wrong:
                if t[truth][c]:
                    print(f"      {truth} 인데 {c} 로 본 드럼: " + ", ".join(
                        f"#{i}" + (f" {complete[i][names[0]]['damage']}" if truth == "damaged" else "") for i in t[truth][c]), flush=True)

    if not args.no_label:
        shots = len(complete) * len(plan.label_shots)
        print(f"  라벨 판독 중: 영상 {shots} 장 (CPU, 한 장 0.3 초쯤이라 {max(1, round(shots * 0.3 / 60))} 분쯤 걸리고 끝나야 출력합니다)", flush=True)
        try:
            report["label"] = read_label_shots(plan, args.data, complete)
            lab = report["label"]
            print("  라벨 판독 (움직이는 드럼): " + ", ".join(
                f"{k} 찾음 {v['found']}/{v['images']} 맞음 {v['correct']} 틀림 {v['wrong']} ({v['mean_ms']} ms)" for k, v in lab["by_shot"].items()), flush=True)
            print(f"      드럼 단위: 정상 {lab['drums']['normal_correct']}/{lab['drums']['normal']}, "
                  f"파손 {lab['drums']['damaged_correct']}/{lab['drums']['damaged']}  (바코드 판독기 {'있음' if lab['zxing'] else '없음'})", flush=True)
        except Exception as exc:
            report["label"] = dict(error=repr(exc))
            print(f"  라벨 판독을 건너뜁니다: {exc!r}", flush=True)

    previous = {}
    path = args.out / "calibration.json"
    if path.is_file():                                           # 같은 영상으로 전에 만든 다른 모델의 기준은 남깁니다
        try:
            old = json.loads(path.read_text(encoding="utf-8"))
            if old.get("data_signature") == signature and old.get("views") == report["views"] and old.get("sensor_noise") == sensor_noise:
                kept = {k: v for k, v in (old.get("shape") or {}).items() if k not in report.get("shape", {})}
                if kept:                                         # 전에 만든 다른 모델의 형상 채널 기준
                    report["shape"] = dict(kept, **report.get("shape", {}))
                previous = {m: v for m, v in old.get("models", {}).items() if m not in report["models"]}
        except ValueError:
            pass
    report["models"].update(previous)
    path.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"INSPECTION_FIT_DONE {path}", flush=True)


if __name__ == "__main__":
    main()
