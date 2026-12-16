# 반입 라인 검사 카메라 노드 하나가 드럼 하나에 낸 판정 (src/nuclear_intake 의 camera 노드 -> conveyor 노드).
# conveyor 노드가 카메라들의 판정을 모아 게이트 경로(외형 · 오염 · 라벨)를 정하고, Cam2 판정으로 ARM #1 이 집을지 정합니다.
std_msgs/Header header
int32 session                   # conveyor 노드의 재생 번호 (Isaac Sim 을 다시 재생하면 늘어남)
int32 drum_index
string camera                   # cam1 | entrance | cam2
string stage                    # gate (외형 · 라벨, 게이트 앞에서 찍음) | pickup (Cam2, 픽업 지점 위에서 찍음)
bool server_ok                  # 검사 서버에 맡겨 판정함. false 면 외형 · 라벨 판정이 없음 (detail 에 이유)

# stage gate: 외형 장면마다 (같은 순서)
string[] views                  # 답이 온 외형 장면 (예: cam1_085)
bool[] appearance_flags         # 색 영상 모델들을 vote 규칙으로 합친 이상 여부
bool[] shape_flags              # 형상 채널(깊이 그림) 이상 여부. shape_used 가 false 면 비어 있음
bool shape_used
string[] missing                # 찍었지만 답이 오지 않은 장면
string label_status             # 라벨 판독 (PASS | MISMATCH | UNREGISTERED | CODE_CONFLICT | RECHECK | RETAKE, 못 읽으면 "")
string label_kind               # intermediate | low | recheck | ...
string label_serial
float32 waited_s                # 마지막 영상을 보낸 뒤 답을 다 받기까지 (실제 초)

# stage pickup (Cam2): 드럼 윗면 원 맞춤
bool pickup_measured            # 윗면 원을 맞춤
bool pickup_ok                  # 허용치 안 (중심 · 높이 · 기울기)
float32 pickup_x                # 잰 드럼 중심 (월드 m)
float32 pickup_y
float32 pickup_offset_m         # 카메라 축(명목 픽업 지점)에서 중심까지
float32 pickup_height_error_m
float32 pickup_tilt_deg

string detail
