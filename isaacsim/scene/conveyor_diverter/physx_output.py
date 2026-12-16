"""PhysX 시뮬레이션 결과를 어디에 쓸지 (Isaac Sim 안에서만 apply 를 부름).

intake_line.sh 는 INTAKE_PHYSX_FABRIC=on 을 기본으로 둡니다. 환경 변수가 없거나 off 면 PhysX 는 물리 스텝마다
움직이는 강체 · 로봇 링크의 자세와 속도를 USD 에 되씁니다 (/physics/updateToUsd). 드럼 · 팔레트 · 오버팩 · 덮개 · 볼트 · 로봇 링크가 늘수록 스텝마다 USD 쓰기와 그 변경 알림 처리
(Fabric · 렌더 동기화)가 메인 스레드에서 늘어납니다.

INTAKE_PHYSX_FABRIC=on: omni.physx.fabric 을 켜고 USD 되쓰기를 끕니다 (Isaac Sim 의 SimulationManager.enable_fabric 과 같은 설정).
PhysX 는 결과를 Fabric 에만 쓰고, 화면은 Fabric 장면 위임자(Isaac Sim 5 기본)가 그대로 그립니다. 라인 코드는 강체 자세를
PhysX 에서 읽으므로 (get_rigidbody_transformation, 로봇은 tensor API) 그대로 돕니다.

주의: 되쓰기를 끄면 USD 의 강체 자세 · 속도 값은 처음 값 그대로 남습니다. 그 값과 같은 값을 USD 에 다시 적으면 변경 알림이
나가지 않아 PhysX 가 모릅니다 (예: 속도 0 을 적어 멈추기). 강체를 USD 로 옮기는 곳은 set_changed 로 적습니다.
"""
from __future__ import annotations

import os
from typing import Callable, Optional

ENV = "INTAKE_PHYSX_FABRIC"
WRITEBACK = ("/physics/updateToUsd", "/physics/updateVelocitiesToUsd", "/physics/updateParticlesToUsd",
             "/physics/updateForceSensorsToUsd")


def enabled() -> bool:
    return os.environ.get(ENV, "").strip().lower() in ("1", "on", "true", "yes")


def apply(notify: Optional[Callable[[str], None]] = None) -> bool:
    """INTAKE_PHYSX_FABRIC=on 이면 omni.physx.fabric 을 켜고 USD 되쓰기를 끕니다. 재생을 누르기 전에 부릅니다. 켰으면 True."""
    if not enabled():
        return False
    import carb
    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled("omni.physx.fabric"):
        manager.set_extension_enabled_immediate("omni.physx.fabric", True)
    settings = carb.settings.get_settings()
    for key in WRITEBACK:
        settings.set_bool(key, False)
    if notify is not None:
        notify(f"[intake] PhysX 결과를 Fabric 에만 씁니다 ({ENV}=on: omni.physx.fabric 켬, USD 되쓰기 끔)")
    return True


def set_changed(attr, value) -> None:
    """USD 속성에 값을 적되, 이미 같은 값이면 다른 값을 한 번 적었다가 적어 변경 알림이 꼭 나가게 합니다.

    PhysX 결과를 USD 에 되쓰지 않으면 (INTAKE_PHYSX_FABRIC=on) 강체의 USD 자세 · 속도는 처음 값 그대로라, 같은 값을 적으면
    PhysX 가 바뀐 것을 모릅니다. 되쓰기를 켠 때도 그대로 맞게 돕니다. 값은 Gf 벡터 (Vec3f · Vec3d) 입니다.
    """
    try:
        same = attr.Get() == value
    except Exception:
        same = False
    if same:
        nudged = type(value)(value)
        nudged[0] = nudged[0] + 1e-4
        attr.Set(nudged)
    attr.Set(value)
