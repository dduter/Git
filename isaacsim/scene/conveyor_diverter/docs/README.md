# conveyor_diverter 설명 페이지

반입 라인의 동작 원리와 ROS 2 구성을 설명하는 HTML 페이지입니다. 페이지마다 폴더 하나에 `index.html` 과 그 페이지가 쓰는 이미지를 함께 둡니다. 이미지는 상대 경로로 참조하므로 폴더째 옮기거나 브라우저로 바로 열면 됩니다.

## 구성

```
docs/
├── hole_detect/        허프 변환 구멍 · 볼트 검출 확인 (hole_detect_check.py 의 실제 렌더 결과)
│   ├── index.html
│   └── body.png · lid.png · match.png · wrist.png
├── principles/        반입 · 재포장 · 체결 라인의 동작 원리 (검사, 위치 추정, 팔 경로, 덮개, 허프 변환, 손목 카메라, 나사 관절 · 토크 정지)
│   ├── index.html
│   └── img/            실행 기록 · 점검 렌더에서 고른 사진 (JPEG, 가로 900 ~ 1500 px)
└── ros_graph/          ROS 2 노드 그래프 · 메시지 순서도 · 토픽 목록 (이미지 없음, 그래프는 SVG)
    ├── index.html
    ├── *.dot · *.svg   전체·반입·웹·순찰·DB 보기 (render_ros_graph.py 생성)
    └── graph_snapshot.json   관측 시점의 ROS 노드·발행·구독·서비스
```

## 보기

```bash
xdg-open isaacsim/scene/conveyor_diverter/docs/principles/index.html
xdg-open isaacsim/scene/conveyor_diverter/docs/ros_graph/index.html
xdg-open isaacsim/scene/conveyor_diverter/docs/hole_detect/index.html
```

## 출처

- 사진은 이 저장소의 Isaac Sim 실행 기록(`isaacsim/scene/artifacts/`, git 제외)과 `hole_detect_check.py` · 재생용 USD 렌더에서 골라 줄인 사본입니다. 원본은 실행할 때마다 다시 생기므로 여기 사본은 페이지용으로만 둡니다.
- `principles/img/tool_p3020.jpg` 는 `isaacsim/doosan_p3020/artifacts/flange_bolt/p3020_bolt_runner.png` 를 줄인 것입니다.
- 수치는 2026-12-15 작업 트리와 그날의 실행 기록 기준입니다. 코드가 바뀌면 페이지가 맞지 않을 수 있습니다.

## ROS 그래프 갱신

`ros_graph/`는 이전 Claude artifact의 중앙 manager·기능별 묶음과 노드 선택 방식을 바탕으로 현재 코드를 반영했습니다. 60 Hz 물리, 원본 영상 판정, 통합 관제·SSE, 제염 복귀, Forklift C, 순찰 사진, DB·선택 실행 KG를 구분합니다. 현재 ROS 도메인 129에서 관측한 40개 노드를 저장했으며 코드 계약과 실행 여부는 구분해 표시합니다.

```bash
python3 isaacsim/scene/conveyor_diverter/render_ros_graph.py
xdg-open isaacsim/scene/conveyor_diverter/docs/ros_graph/index.html
```

Graphviz `dot`이 필요합니다. 생성된 HTML·DOT·SVG는 직접 수정하지 않고 `render_ros_graph.py`의 연결 모델을 수정한 뒤 재생성합니다. 관측 시점은 `graph_snapshot.json`에 있습니다. HTML은 외부 CDN 없이 동작하며 노드/토픽 검색, 연결 강조, 보기별 SVG 저장을 제공합니다. PNG와 브라우저 미리보기는 `scene/artifacts/conveyor_diverter/ros_graph/`에 생성합니다.
