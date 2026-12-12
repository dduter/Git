# kawasaki_rs080n (`ARM #3`)

재포장 핫셀(`7.60 m × 7.80 m`) 북동쪽 대각 무간섭 위치(`(13.15, 6.45, 0.35)`, 서향 `yaw=180°`)에 배치되어 **320L 차폐 오버팩의 뚜껑 픽업 · 정밀 안착 · 모듈형 체결**을 수행하는 `Kawasaki RS080N` (`80 kg` 가반하중, `2.10 m` 리치) 전용 모듈입니다.

## 역할 분담 및 교대 안전 인터록 (`ARM #2` → `ARM #3`)
1. **`ARM #2` (`FANUC M-900iB/700E`, 서측 `(10.30, 5.20, 0.35)`)**: `Bypass (8.85, 4.00)` 또는 `DeconFail (8.85, 6.40)`에서 `200L` 폐기물 드럼(`100~380 kg`)을 집어 `OverpackLoad (11.95, 5.20)`의 빈 `320L` 오버팩 안에 적입한 뒤 서측 홈으로 완전히 퇴피합니다.
2. **구역 핸드셰이크 인터록 (`ISO10218_ARM2_HOTCELL_ZONE_INTERLOCK`)**: `ARM #2`가 작업 중일 때 `ARM #3`는 북동쪽 안전 홈(`joint1 = +90°`)에서 대기하며, 반대로 `ARM #3`가 뚜껑 작업 중일 때는 `ARM #2`가 중앙 오버팩 구역 진입을 일시정지합니다.
3. **`ARM #3` (`Kawasaki RS080N`, 북동측 `(13.15, 6.45, 0.35)`)**:
   - 공식 NVIDIA 에셋(`Isaac/Robots/Kawasaki/RS080N/rs080n_onrobot_rg2.usd`)에 기본 부착된 소형 `OnRobot RG2` 2핑거 그리퍼를 비활성화하고, 모듈형 뚜껑 핸들링 어댑터(`ModularLidToolAdapter`)를 `link6` 플랜지에 장착합니다.
   - 바로 옆 북동측 뚜껑 매거진(`(13.15, 7.95)`, 거리 `1.50 m`)에서 `6 kg` `320L` 덮개를 픽업해 가이드 포스트(`Z = 1.30 m`) 위로 수직 상승(`Z_tcp = 1.72 m`)한 뒤 `OverpackLoad (11.95, 5.20)`(거리 `1.733 m`)에 `0.045 m/s` 저속 수직 안착시킵니다 (`/Overpack320L` `lid` variant: `none → on`).
   - **체결 방식 확정 (`fastening_mode = "LEVER_LOCK_BAND"`, 무볼트 레버-락 클램프 링)**: 팀 공식 `overpack_320L.usd` 에셋의 V-단면 클램프 밴드(`Ø713 mm`) 형상과 원전 핫셀 무볼트 원격 체결 표준에 맞춰 **3-죠 림 클램핑 스파이더 그리퍼 + 스프링 홀드다운 플래튼 + 접선 캠-레버 클로저 암**(`31 kg` 헤드 + `6 kg` 뚜껑 = `37 kg`, 정격 `80 kg`의 `46.25%`)이 기본 적용되어 있습니다. **4단계 무볼트 공정**(3-죠 림 하부 언더훅 체결·픽업 → `-6 mm` 센터 플래튼 `1,100 N` 가스켓·V-밴드 압축(`토글 레버 105° OPEN`) → 접선 캠-레버 암 스윕으로 안전 오렌지 오버센터 토글 레버 `105° → 0°` 밀착 폴딩 잠금 `85 Nm` + 스프링 세이프티 키퍼 걸쇠 체결 → 3-죠 개방·수직 퇴피 및 상태 LED `Blue→Amber→Cyan→Green`)을 수행하며, 잠금 즉시 3D 방사능 필드에 **86% 차폐 감쇠(`×0.14`)**가 반영됩니다. (`BAYONET_LOCK_BOLT` / `C_SPLIT_CLAMP` / `D_COLLET_CRIMP` / `E_ORBITAL_WELD` / `F_SERVO_CGUN`도 파라미터로 전환 가능)
   - `ARM #3`가 밀봉 완료 후 북동 안전 홈으로 복귀해야만 핫셀 반출 에어락(`hotcell_exit_airlock`)이 열리고 남측 터널에서 다음 `[1×1 팔레트 + 빈 320L 오버팩]`이 자동 보충됩니다.

## 단위 테스트 실행
```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  python3 -m pytest -q isaacsim/kawasaki_rs080n/test_kawasaki_rs080n.py
```
