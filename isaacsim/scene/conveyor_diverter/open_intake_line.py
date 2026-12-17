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
import atexit
import json
import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time
import traceback

import carb
import omni.kit.app
import omni.timeline
import omni.usd

_TOP_RECORDER = None


def _start_top_recorder(stage):
    """INTAKE_RECORD_TOP_MP4=<경로> 가 있으면 천장을 숨기고 TOP 뷰(1280x800)만 MP4 로 녹화합니다.
    실패해도 시뮬레이션은 계속 돌도록 모든 예외를 삼킵니다."""
    out_path = os.environ.get("INTAKE_RECORD_TOP_MP4", "").strip()
    if not out_path:
        return None
    try:
        import numpy as np
        import omni.replicator.core as rep
        from pxr import Gf, Usd, UsdGeom
        from facility import capture_views

        ffmpeg = shutil.which("ffmpeg")
        if not ffmpeg:
            print("[intake] TOP 녹화 생략: ffmpeg 를 찾지 못했습니다", flush=True)
            return None
        res_env = os.environ.get("INTAKE_RECORD_RES", "").strip().lower()
        if "x" in res_env:
            rw, rh = res_env.split("x", 1)
            w, h = max(320, int(rw)), max(240, int(rh))
        else:
            w, h = 1280, 800
        fps = max(1.0, float(os.environ.get("INTAKE_RECORD_TOP_FPS", "10")))
        director_on = os.environ.get("INTAKE_DIRECTOR_CAM", "off").lower() in ("1", "on", "true", "yes")
        live_shm = os.environ.get("INTAKE_RECORD_LIVE_SHM", "").strip()
        out_file = Path(out_path).expanduser().resolve()
        out_file.parent.mkdir(parents=True, exist_ok=True)

        cam_path = "/World/TopRecordCam"
        cam_xf_op = None
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            roof = stage.GetPrimAtPath("/World/Facility/Roof")
            if roof and roof.IsValid():
                UsdGeom.Imageable(roof).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
            lighting = stage.GetPrimAtPath("/World/Facility/Lighting")
            if lighting and lighting.IsValid():
                for p in Usd.PrimRange(lighting):
                    if p.GetName() in ("Housing", "Diffuser"):
                        UsdGeom.Imageable(p).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
            cam = UsdGeom.Camera.Define(stage, cam_path)
            cam.GetFocalLengthAttr().Set(24.0 if director_on else 28.0)
            cam.GetHorizontalApertureAttr().Set(36.0)
            cam.GetVerticalApertureAttr().Set(36.0 * float(h) / float(w))
            cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.5, 200.0))
            xf = UsdGeom.Xformable(cam)
            xf.ClearXformOpOrder()
            if director_on:
                cam_xf_op = xf.AddTransformOp()
                m0 = Gf.Matrix4d().SetLookAt(Gf.Vec3d(14.5, 31.0, 6.5), Gf.Vec3d(12.5, 25.0, 1.0), Gf.Vec3d(0.0, 0.0, 1.0))
                cam_xf_op.Set(m0.GetInverse())
            else:
                xf.AddTranslateOp().Set(Gf.Vec3d(21.6, 14.0, 36.0))

        product = rep.create.render_product(cam_path, (w, h))
        annot = rep.AnnotatorRegistry.get_annotator("rgb", device="cuda")
        annot.attach([product])

        cmd = [
            ffmpeg, "-y", "-loglevel", "error",
            "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", f"{fps:g}", "-i", "pipe:0",
            "-c:v", "libx264", "-pix_fmt", "yuv420p", "-preset", "ultrafast", "-crf", "23",
            "-movflags", "+frag_keyframe+empty_moov+default_base_moof", str(out_file),
        ]
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        q: queue.Queue = queue.Queue(maxsize=2)
        state = {"frames": 0, "last": 0.0, "closed": False, "fps_t": time.monotonic(), "fps_n": 0, "fps": 0.0, "hud": ""}
        interval = 1.0 / fps
        show_hud = os.environ.get("INTAKE_RECORD_TOP_HUD", "on").lower() not in ("0", "off", "false", "no")

        def _read_sys_hud() -> str:
            vram = ""
            try:
                out = subprocess.check_output(
                    ["nvidia-smi", "--query-gpu=memory.used,memory.total,utilization.gpu", "--format=csv,noheader,nounits"],
                    text=True, timeout=0.8,
                ).strip().splitlines()[0]
                used, total, util = [s.strip() for s in out.split(",")]
                vram = f"VRAM {int(used)/1024:.1f}/{int(total)/1024:.1f}GB ({util}%)"
            except Exception:
                vram = ""
            ram = ""
            try:
                info = {}
                with open("/proc/meminfo", "r", encoding="utf-8") as fh:
                    for ln in fh:
                        k, v = ln.split(":", 1)
                        info[k] = int(v.strip().split()[0])
                tot_g = info["MemTotal"] / 1048576.0
                used_g = (info["MemTotal"] - info.get("MemAvailable", 0)) / 1048576.0
                ram = f"RAM {used_g:.1f}/{tot_g:.0f}GB"
            except Exception:
                ram = ""
            return "  |  ".join(p for p in (vram, ram) if p)

        def _hud_worker():
            while not state["closed"]:
                state["hud"] = _read_sys_hud()
                time.sleep(1.0)

        if show_hud:
            threading.Thread(target=_hud_worker, name="top_mp4_hud", daemon=True).start()

        def _draw_hud(img):
            try:
                import cv2
                tl = omni.timeline.get_timeline_interface()
                sim_t = float(tl.get_current_time()) if tl is not None else 0.0
                text = f"FPS {state['fps']:.1f}  |  Sim t={sim_t:.1f}s"
                if state["hud"]:
                    text = f"{text}  |  {state['hud']}"
                if director_on:
                    text = f"{text}  |  CAM:{cam_state['mode'].upper()}"
                cv2.rectangle(img, (10, 8), (min(w - 10, 14 + len(text) * 10), 38), (12, 16, 22), -1)
                cv2.putText(img, text, (16, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (235, 245, 255), 1, cv2.LINE_AA)
            except Exception:
                pass
            return img

        def _writer():
            try:
                while True:
                    chunk = q.get()
                    if chunk is None:
                        break
                    if proc.stdin and proc.poll() is None:
                        proc.stdin.write(chunk)
                        state["frames"] += 1
            except Exception:
                pass
            finally:
                try:
                    if proc.stdin:
                        proc.stdin.close()
                except Exception:
                    pass
                try:
                    proc.wait(timeout=5.0)
                except Exception:
                    proc.kill()

        th = threading.Thread(target=_writer, name="top_mp4_writer", daemon=True)
        th.start()

        cam_state = {
            "eye": [14.5, 31.0, 6.5],
            "tgt": [12.5, 25.0, 1.0],
            "mode": "gate",
        }
        cam_presets = {
            "gate": ([16.5, 21.2, 7.5], [12.0, 24.5, 1.0]),
            "arm1": ([19.8, 15.5, 6.2], [14.2, 21.0, 1.0]),
            "hotcell": ([16.8, 1.6, 6.2], [11.8, 5.2, 1.0]),
            "storage": ([27.5, 13.5, 11.0], [36.5, 16.5, 0.8]),
            "overview": ([22.0, 13.5, 22.0], [22.0, 14.5, 0.0]),
        }

        def _prim_world_xyz(prim_path: str):
            try:
                prim = stage.GetPrimAtPath(prim_path)
                if prim and prim.IsValid():
                    t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
                    return [float(t[0]), float(t[1]), float(t[2])]
            except Exception:
                pass
            return None

        def _update_director_cam():
            if not director_on or cam_xf_op is None:
                return
            mode = cam_state["mode"]
            try:
                p = Path("/tmp/demo_cam_mode")
                if p.exists():
                    m = p.read_text(encoding="utf-8").strip().lower()
                    if m:
                        mode = m
                        cam_state["mode"] = m
            except Exception:
                pass
            if mode == "forklift":
                pos = _prim_world_xyz("/World/Robots/ForkliftC")
                if pos is not None:
                    want_eye = [max(2.0, min(41.0, pos[0] - 4.8)), max(1.0, min(27.0, pos[1] - 5.5)), 5.8]
                    want_tgt = [pos[0], pos[1], 1.0]
                else:
                    want_eye, want_tgt = cam_presets["storage"]
            elif mode == "patrol":
                pos = _prim_world_xyz("/World/Robots/NovaCarter")
                if pos is not None:
                    want_eye = [max(2.0, min(41.0, pos[0] - 3.8)), max(1.0, min(27.0, pos[1] - 4.5)), 4.6]
                    want_tgt = [pos[0], pos[1], 0.6]
                else:
                    want_eye, want_tgt = cam_presets["storage"]
            else:
                want_eye, want_tgt = cam_presets.get(mode, cam_presets["overview"])
            a = 0.10
            cam_state["eye"] = [cam_state["eye"][i] + a * (want_eye[i] - cam_state["eye"][i]) for i in range(3)]
            cam_state["tgt"] = [cam_state["tgt"][i] + a * (want_tgt[i] - cam_state["tgt"][i]) for i in range(3)]
            try:
                with Usd.EditContext(stage, stage.GetSessionLayer()):
                    mat = Gf.Matrix4d().SetLookAt(
                        Gf.Vec3d(*cam_state["eye"]), Gf.Vec3d(*cam_state["tgt"]), Gf.Vec3d(0.0, 0.0, 1.0)
                    )
                    cam_xf_op.Set(mat.GetInverse())
            except Exception:
                pass

        def _on_update(_evt):
            if state["closed"] or proc.poll() is not None:
                return
            _update_director_cam()
            now = time.monotonic()
            state["fps_n"] += 1
            dt_fps = now - state["fps_t"]
            if dt_fps >= 1.0:
                state["fps"] = state["fps_n"] / dt_fps
                state["fps_n"] = 0
                state["fps_t"] = now
            if now - state["last"] < interval:
                return
            try:
                arr = capture_views.host(annot.get_data())
                if arr.ndim == 3 and arr.shape[0] == h and arr.shape[1] == w and arr.shape[2] >= 3:
                    rgb = np.ascontiguousarray(arr[:, :, :3], dtype=np.uint8)
                    if show_hud:
                        rgb = _draw_hud(rgb)
                    if live_shm:
                        try:
                            import cv2
                            tmp_shm = f"{live_shm}.tmp.jpg"
                            cv2.imwrite(tmp_shm, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 88])
                            os.replace(tmp_shm, live_shm)
                        except Exception:
                            pass
                    raw = rgb.tobytes()
                    try:
                        q.put_nowait(raw)
                        state["last"] = now
                    except queue.Full:
                        pass
            except Exception:
                pass

        def _close(*_a):
            if state["closed"]:
                return
            state["closed"] = True
            try:
                q.put_nowait(None)
            except Exception:
                pass
            th.join(timeout=3.0)
            print(f"[intake] TOP 녹화 종료: {out_file} ({state['frames']} frames)", flush=True)

        app = omni.kit.app.get_app()
        sub_upd = app.get_update_event_stream().create_subscription_to_pop(_on_update, name="top_mp4_record")
        sub_end = app.get_shutdown_event_stream().create_subscription_to_pop(_close, name="top_mp4_close")
        atexit.register(_close)
        print(f"[intake] TOP 뷰 녹화 시작: {out_file} ({w}x{h} @ {fps:g} fps)", flush=True)
        return (sub_upd, sub_end, _close)
    except Exception as exc:
        print(f"[intake] 경고: TOP 뷰 녹화 초기화 실패 ({exc!r}) -> 녹화 없이 계속 진행", flush=True)
        return None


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
        global _TOP_RECORDER
        _TOP_RECORDER = _start_top_recorder(omni.usd.get_context().get_stage())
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
            fork = getattr(arm, "forklift", None) if arm is not None else None
            if fork is not None and fork.failed is None:
                fk_busy = bool(fork.carried is not None or fork.pending or fork.overpacks or fork.requests
                               or getattr(fork, "waiting_refill", None))
                arm_busy = arm_busy or fk_busy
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
