# rokey_isaacsim_project

Isaac Sim 프로젝트에서 실제로 사용하는 것만 모은 저장소입니다.

## 구조

```
isaacsim/            Isaac Sim 에셋·USD·실행 코드
├── scene/           공용 환경 (방사성폐기물 용기 에셋 및 36.0m×20.0m 중형 차폐 시설 씬)
├── nova_carter/     순찰로봇 (Nova Carter 센서 프루닝 · ROS 2 OmniGraph 설정)
└── fanuc_m900ib700e/ 로봇팔 (FANUC M-900iB/700E + 200L 드럼 갈고리 그리퍼)
src/                 ROS 2 패키지
├── nuclear_interfaces/
└── nuclear_fleet_nav/
```

`isaacsim/` 아래에는 `scene`과 로봇 이름별 디렉토리를 둡니다. 로봇을 추가할 때는 로봇 이름으로 디렉토리를 만들고 아래 규칙으로 채웁니다.

| 하위 디렉토리 | 내용 |
| --- | --- |
| `assets/` | USD가 참조하는 재료. 원본 mesh, URDF·MJCF, 텍스처가 딸린 개별 에셋(용기, 소품) |
| `usd/` | Isaac Sim에서 여는 USD. 로봇 USD와 이를 배치한 씬 |
| 그 외 | 로봇별 기능 코드와 설정 |

USD끼리는 상대 경로로 참조하므로 `assets/`와 `usd/`의 상대 위치를 유지해야 합니다. 파일을 옮기면 참조도 함께 고쳐야 합니다.

## 디렉토리별 안내

| 경로 | 내용 | 문서 |
| --- | --- | --- |
| `isaacsim/scene` | 200L 드럼, 손상 드럼 4종, 320L 오버팩, HIC, 16-pack 콘크리트 용기, 목재 팔레트와 배치 씬 2개. 생성 도구 포함 | [README](isaacsim/scene/README.md) |
| `isaacsim/scene/facility` | `36.0m × 20.0m` 차폐 시설 3D 빌더(0.8~1.0m 차폐벽·납유리 핫셀·32슬롯 `PointInstancer`), 3단계 제염 자동문·에어락(`--decon-time-scale`), 3분기 컨베이어 및 `sim_runner.py` | [README](isaacsim/scene/facility/README.md) |
| `isaacsim/nova_carter` | Nova Carter 순찰로봇 미사용 센서 프루닝(FPS 최적화), `/nova_carter` OmniGraph 설정, On-Demand 스냅샷 카메라 헬퍼 | [README](isaacsim/nova_carter/README.md) |
| `isaacsim/fanuc_m900ib700e` | FANUC M-900iB/700E 로봇팔 + 방사상 4갈고리 그리퍼(200L 드럼용). 로봇 · 그리퍼 USD, 그리퍼 생성기, CPU 기구학, Isaac Sim 시험 코드(G1~G13) | [README](isaacsim/fanuc_m900ib700e/README.md) |
| `src/nuclear_interfaces` | 프로젝트 공용 ROS 2 메시지·서비스·액션 인터페이스 | - |
| `src/nuclear_fleet_nav` | Nova Carter Nav2 자율 순찰(`720×400` 정적 맵), 이중 에어락 3단계 제염 핸드셰이크, 지게차 양보, ALARA 방사선 안전 대피 패키지 | - |

## 원본에서 가져오지 않은 것

- `Newton_physics/` 전체: Newton 시뮬레이터용 코드와 자산, 웹캠 teleop, Fanuc M-900iB/700, Spot
- ROBOTIS AI Sapiens K1 + HX5: `isaac_sim/`의 로봇 USD, 보행 policy, teleop 실행기
- Doosan M0609: `isaacpjt/M0609`의 로봇 USD·예제(L4~L7)와 `src/m0609` ROS 2 패키지
- 실행 기록: `artifacts/`의 벤치마크·검증 결과, 빌드 로그, `checksums.json`
- 수업 연습 파일: `src/basic/`
