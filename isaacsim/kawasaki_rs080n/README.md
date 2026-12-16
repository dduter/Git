# kawasaki_rs080n (`ARM #3`)

재포장 핫셀(`7.60 m × 7.80 m`) 북동쪽 대각 무간섭 위치(`(13.15, 6.45, 0.35)`, 서향 `yaw=180°`)에 배치되어 **320L 차폐 오버팩의 뚜껑 안착 비전 검증 및 무볼트 V-밴드 토글 레버 체결 전담**을 수행하는 `Kawasaki RS080N` (`80 kg` 가반하중, `2.10 m` 리치) 모듈입니다.

## 역할 분담 및 교대 안전 인터록 (`ARM #2` → `ARM #3`)
1. **`ARM #2` (`FANUC M-900iB/700E`, 서측 `(10.30, 5.20, 0.35)`)**:
   - `Bypass (8.85, 4.00)` 또는 `DeconFail (8.85, 6.40)`에서 `200L` 폐기물 드럼(`100~380 kg`)을 집어 `OverpackLoad (11.95, 5.20)`의 빈 `320L` 오버팩 안에 적입합니다.
   - 적입 직후 같은 4-훅 방사형 그리퍼로 핫셀 북서측 `LidStand320L (10.30, 7.20)`(`r = 2.00 m`)에 적재된 팀 공식 `overpack_320L.usd` 뚜껑(200L 드럼 상부 차임과 동일 규격의 원격 파지 칼라 `r = 0.3075 m` 장착)을 집어 `OverpackLoad` 위에 수직 안착시킨 뒤 서측 안전 홈(`J1 = -160°`)으로 완전히 퇴피합니다.
2. **구역 핸드셰이크 인터록 (`ISO10218_ARM2_HOTCELL_ZONE_INTERLOCK`)**: `ARM #2`가 작업 중일 때 `ARM #3`는 북동쪽 안전 홈(`joint1 = +90°`)에서 대기하며, `ARM #3` 체결 중에는 `ARM #2`의 핫셀 진입을 차단합니다.
3. **`ARM #3` (`Kawasaki RS080N`, 체결 전담, `kawasaki_fastener_controller.py`)**:
   - 공식 NVIDIA 에셋(`rs080n_onrobot_rg2.usd`)의 기본 RG2 그리퍼를 비활성화하고, **소형 캠-롤러 V-밴드 클로저 헤드(`14 kg` = 정격 `17.5%`, J5 모멘트 `32.95 Nm` = `8.41%`) + 손목 검사 카메라(`WristCamera/Camera`) + 5색 상태 LED 링**을 장착합니다.
   - **2단계 체결 시퀀스**:
     1) **`VISION_VERIFY_LID_SEATED` (보라색 LED)**: `LidSeatingVerifier`(`fake` 기본 / `callable` 실영상 모델 플러그인)로 동심 오차(`≤ 4 mm`), 안착 틈새(`≤ 3 mm`), 기울기(`≤ 0.8°`)를 검사합니다. 불합격 시 레버를 잠그지 않고 즉시 수직 퇴피(`RED LED` 경보)합니다.
     2) **`FASTEN_LEVER_OVER_CENTER_CLOSE` (주황→초록 LED)**: 브론즈 캠-롤러가 `+120°` 림 원호를 따라 스윕하며 오렌지 오버센터 토글 레버를 `105° → 0°`로 폴딩해 `4,200 N` 후프 장력·스프링 세이프티 키퍼 잠금을 완료하고, 3D 방사능 필드에 **86% 차폐 감쇠(`×0.14`)**를 즉시 반영합니다.
   - `ARM #3`가 북동 안전 홈으로 복귀해야만 핫셀 반출 에어락(`hotcell_exit_airlock`)이 열리고 밀봉된 320L 오버팩 유닛이 `ExitDock (15.95, 5.20)`으로 반출되어 `Forklift B`에 인계됩니다.

## 단위 테스트 실행
```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  python3 -m pytest -q isaacsim/kawasaki_rs080n/test_kawasaki_rs080n.py
```
