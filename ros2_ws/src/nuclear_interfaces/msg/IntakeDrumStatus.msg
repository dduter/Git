# 반입 라인 드럼 하나의 진행 (src/nuclear_intake 의 conveyor 노드 -> manager 노드, /intake/conveyor/drum_status)
std_msgs/Header header          # stamp: 시뮬레이션 시각 (Isaac Sim 재생 시작부터), frame_id: 비움
int32 session                   # Isaac Sim 재생 번호 (conveyor 노드가 라인 배치를 받을 때마다 1 씩 늘림)
int32 drum_index
string serial
string stage                    # fed | gating | gated | at_pickup | palletized | exited | at_stand | packed | lost
string route                    # 게이트 판정: straight | divert | decon ("" = 아직)
string[] reasons                # 경로를 정한 사유
float32 dose_measured_msvh      # 게이트 선량 계측 (gated 부터)
string verdict_source           # 외형 판정 입력의 출처: model | preset ("" = 아직)
string exit_route               # 나간 쪽 (exited): straight | divert | decon
string sensor_exit              # 광전 센서로 확인한 쪽 ("" = 확인 못 함)
string taken_by                 # 끝에서 가져간 쪽: external (ARM #1) | stand_in | tunnel ("" = 없음)
bool ok                         # 나감: 판정한 경로로 나갔고 잃지 않았는지
string detail                   # 사람이 읽는 설명 (잃은 이유 등)
