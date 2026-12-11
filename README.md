# rokey_isaacsim_project

Isaac Sim 프로젝트에서 실제로 사용하는 것만 모은 저장소입니다. `rokey_project_b1_pjt3`의 `wonjun` 브랜치에서 골라 옮겼습니다.

## 구조

```
isaacsim/            Isaac Sim 에셋·USD·실행 코드
└── scene/           공용 환경 (방사성폐기물 용기 씬)
src/                 ROS 2 패키지 (아직 없음)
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
| `isaacsim/scene` | 200L 드럼, 손상 드럼 4종, 320L 오버팩, HIC, 16-pack 콘크리트 용기와 배치 씬 2개. 생성 도구 포함 | [README](isaacsim/scene/README.md) |
| `isaacsim/fanuc_m900ib700e` | FANUC M-900iB/700E 로봇팔 + 방사상 4갈고리 그리퍼(200L 드럼용). 로봇 · 그리퍼 USD, 그리퍼 생성기, CPU 기구학, Isaac Sim 시험 코드(G1~G13) | [README](isaacsim/fanuc_m900ib700e/README.md) |

## 원본에서 가져오지 않은 것

- `Newton_physics/` 전체: Newton 시뮬레이터용 코드와 자산, 웹캠 teleop, Fanuc M-900iB/700, Spot
- ROBOTIS AI Sapiens K1 + HX5: `isaac_sim/`의 로봇 USD, 보행 policy, teleop 실행기
- Doosan M0609: `isaacpjt/M0609`의 로봇 USD·예제(L4~L7)와 `src/m0609` ROS 2 패키지
- 실행 기록: `artifacts/`의 벤치마크·검증 결과, 빌드 로그, `checksums.json`
- 수업 연습 파일: `src/basic/`
