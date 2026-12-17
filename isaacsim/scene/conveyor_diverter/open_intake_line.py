"""Isaac Sim 전체 앱(isaac-sim.sh) 안에서 도는 스크립트: 반입 라인 USD 를 열고, (선택) 재생하고, (선택) 끝나면 닫습니다.

intake_line.sh 가 이렇게 부릅니다. 직접 부를 일은 없습니다.

    isaac-sim.sh --exec "<이 파일> <usd 경로> [--play] [--drums N] [--collect] [--sec S] [--summary <json 경로>]"

  --play      열고 나서 재생을 누릅니다
  --drums N   드럼 N 개가 라인을 다 지나가면 결과를 --summary 에 쓰고 Isaac Sim 을 닫습니다
  --collect   올리기로 한 드럼(기준용 영상 모으기: inspection.yaml 의 calibration.drums)이 다 지나가면 같은 일을 합니다
  --sec S     재생한 지 S 초(시뮬레이션 시간)가 되면 같은 일을 합니다

--drums, --collect, --sec 이 없으면 열기(와 재생)만 하고 창을 그대로 둡니다.
"""
import argparse
import asyncio
import json
import os
from pathlib import Path
import sys
import threading
import time
import traceback

import carb
import omni.kit.app
import omni.timeline
import omni.usd


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("usd")
    ap.add_argument("--play", action="store_true")
    ap.add_argument("--drums", type=int, default=0)
    ap.add_argument("--collect", action="store_true")
    ap.add_argument("--sec", type=float, default=0.0)
    ap.add_argument("--summary", default="")
    return ap.parse_args()


async def run(args):
    app = omni.kit.app.get_app()
    result = dict(usd=args.usd, opened=False)
    code = 1
    try:
        for _ in range(30):
            await app.next_update_async()
        ok, error = await omni.usd.get_context().open_stage_async(args.usd)
        result["opened"] = bool(ok)
        if not ok:
            raise RuntimeError(f"스테이지를 열지 못했습니다: {args.usd}: {error}")
        for _ in range(90):                                     # 재질 · 텍스처가 올라올 시간
            await app.next_update_async()
        # INTAKE_PHYSX_FABRIC=on: 재생 전에 PhysX 결과를 Fabric 에만 쓰게 (physx_output.py)
        scene_dir = str(Path(__file__).resolve().parents[1])
        if scene_dir not in sys.path:
            sys.path.append(scene_dir)
        from conveyor_diverter import physx_output
        from conveyor_diverter.build_intake_line import PHYSICS_HZ
        from conveyor_diverter.diverter_usd import set_physics_rate
        from pxr import Usd

        # 기존 USD도 재생 전에 변경합니다. 실행별 설정은 세션 레이어에만 씁니다.
        physics_hz = int(os.environ.get("INTAKE_PHYSICS_HZ", str(PHYSICS_HZ)))
        if physics_hz <= 0:
            raise ValueError("INTAKE_PHYSICS_HZ 는 양의 정수여야 합니다")
        stage = omni.usd.get_context().get_stage()
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            set_physics_rate(stage, physics_hz)
        result["physics_hz"] = physics_hz
        print(f"[intake] 물리 스텝: {physics_hz} Hz (dt={1.0 / physics_hz:.6f}s)", flush=True)

        physx_output.apply(lambda text: print(text, flush=True))
        # INTAKE_PATROL_LIDAR=physx (기본): 순찰 Carter 의 앞 2D 라이다를 PhysX 로 (세션 레이어, nova_carter/intake_patrol.py)
        isaacsim_dir = str(Path(__file__).resolve().parents[2])
        if isaacsim_dir not in sys.path:
            sys.path.append(isaacsim_dir)
        from nova_carter import intake_patrol

        intake_patrol.prepare_lidar(omni.usd.get_context().get_stage(), lambda text: print(text, flush=True))
        # INTAKE_PATROL_TRIM=on (기본): Carter TF 를 정적 TF 로 드물게, 쓰지 않는 IMU 를 끔 (세션 레이어, nova_carter/ros_graph_trim.py)
        from nova_carter import ros_graph_trim

        ros_graph_trim.prepare(omni.usd.get_context().get_stage(), lambda text: print(text, flush=True))
        if not (args.play or args.drums or args.sec or args.collect):
            return
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        if not (args.drums or args.sec or args.collect):
            return
        runtime = None
        for _ in range(1200):
            await app.next_update_async()
            module = sys.modules.get("conveyor_diverter.line_runtime")
            if module is not None and module.ACTIVE:
                runtime = module.ACTIVE[-1]
                break
        if runtime is None:
            raise RuntimeError("재생했지만 반입 라인이 시작되지 않았습니다 (스크립트 실행이 허용되지 않았거나 시작 오류)")
        wall, frames, told = time.time(), 0, 0
        while True:
            await app.next_update_async()
            frames += 1
            if runtime not in module.ACTIVE:
                raise RuntimeError("반입 라인이 실행 중에 멈췄습니다 (위의 [intake] 오류를 보세요)")
            done = len(runtime.finished)
            if done >= told + 10:
                told = done
                print(f"[intake] 진행: 드럼 {done} 개 통과, t={runtime.time:.0f}s, "
                      f"{frames / max(time.time() - wall, 1e-6):.0f} 프레임/초", flush=True)
            arm = getattr(runtime, "palletizer", None)          # 로봇이 마지막 드럼을 내려놓고 돌아올 때까지 기다립니다
            arm_busy = arm is not None and arm.failed is None and (
                arm.job is not None or getattr(arm, "_planning", None) is not None or arm.executor.is_busy)
            repack = getattr(runtime, "repack", None)           # 재포장 라인에 남은 드럼이 없을 때까지
            arm_busy = arm_busy or (repack is not None and repack.busy)
            if args.drums and done >= args.drums and not arm_busy:
                break
            if args.collect and runtime.mix.count and done >= runtime.mix.count:
                break
            if args.sec and runtime.time >= args.sec:
                break
        summary = runtime.summary()
        result.update(summary=summary, frames=frames, wall_s=round(time.time() - wall, 1))
        timeline.stop()
        for _ in range(20):
            await app.next_update_async()
        code = 0
    except Exception:
        result["exception"] = traceback.format_exc()
        carb.log_error(result["exception"])
        print(result["exception"], flush=True)
    finally:
        if args.summary:
            with open(args.summary, "w", encoding="utf-8") as f:
                json.dump(result, f, ensure_ascii=False, indent=1, default=str)
        if args.drums or args.sec or args.collect or "exception" in result:
            print(f"INTAKE_LINE_DONE code={code}", flush=True)
            app.post_quit(code)
            # 렌더 제품을 쓴 뒤에는 앱이 끝나는 도중에 멈춰 있는 일이 있어, 15 초 안에 안 끝나면 프로세스를 닫습니다.
            killer = threading.Timer(15.0, lambda: os._exit(code))
            killer.daemon = True
            killer.start()


asyncio.ensure_future(run(parse_args()))
