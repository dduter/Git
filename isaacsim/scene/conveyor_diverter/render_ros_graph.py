"""현재 코드 계약과 저장한 ROS 관측으로 오프라인 SVG·HTML 그래프를 다시 만듭니다.

저장소 어디서든 python3 <이 파일> 실행. Graphviz dot 필요.
관측 갱신은 docs/ros_graph/graph_snapshot.json을 도메인 129의 새 관측으로 교체합니다.
"""
from pathlib import Path
import json,subprocess,html,shutil,datetime
root=Path(__file__).resolve().parents[3];out=root/'isaacsim/scene/conveyor_diverter/docs/ros_graph';artifact=root/'isaacsim/scene/artifacts/conveyor_diverter/ros_graph'
artifact.mkdir(parents=True, exist_ok=True)
live=json.loads((out/'graph_snapshot.json').read_text());live_names={r['name']for r in live['nodes']}
N={}
def node(k,label,group,role,ros='',source='',optional=False):N[k]=dict(label=label,group=group,role=role,ros=ros,source=source,optional=optional,observed=ros in live_names if ros else None)
node('user','운영자 · 브라우저','web','관제·검사·사건 사진·운전 조작. 웹은 HTTP, ROS 토픽에 직접 연결하지 않음.')
node('manager','nuclear_manager_node','manager','시설 안전·반입 운전·지게차 임무·웹 relay. 관제 HTTP 8090도 이 프로세스 내부.','/nuclear_manager_node','ros2_ws/src/nuclear_manager/nuclear_manager/manager_node.py')
node('conveyor','conveyor','line','분기·투입·픽업·로봇 작업 배분. 제염 드럼 장부 유지.','/intake/conveyor','ros2_ws/src/nuclear_intake/nuclear_intake/conveyor_node.py')
node('cam1','cam1 · RGB-D + 라벨','line','원본 RGB·깊이로 외형·형상 및 Code128·인쇄 번호 판독. 보통 GPU 도커에서 실행.','/intake/cam1','ros2_ws/src/nuclear_intake/nuclear_intake/camera_node.py')
node('entrance','entrance · RGB-D','line','입구 D455 외형·형상 판정. 모델은 이 노드 내부에서 실행.','/intake/entrance','ros2_ws/src/nuclear_intake/nuclear_intake/camera_node.py')
node('cam2','cam2 · 픽업 깊이','line','픽업 중심·기울기·높이 측정.','/intake/cam2','ros2_ws/src/nuclear_intake/nuclear_intake/camera_node.py')
for k,role in [('arm1','팔레타이징·팔레트 교체'),('arm2','오버팩 투입·덮개'),('arm3','Doosan P3020 볼트 8개 체결')]:node(k,k+' · '+role,'line',role,'/intake/'+k)
node('bridge','monitor_bridge','web','manager가 relay한 검사·이미지·공정 이벤트를 TCP feed로 전달.','/intake/monitor_bridge','ros2_ws/src/nuclear_intake_monitor_bridge/nuclear_intake_monitor_bridge/bridge_node.py')
node('monitor','monitor_server.py\nHTTP 47615 · feed 47614','web','ROS 노드가 아닌 Python HTTP/SSE 서버. 관제 /inspection/을 통해 같은 브라우저 주소에서 접근.','','isaacsim/scene/monitoring/monitor_server.py')
node('patrol','patrol manager','patrol','순찰 임무·점검 목록·비상 정지·상태.','/patrol/manager')
node('pnav','patrol navigator','patrol','Nav2 목적지 주행·점검 요청.','/patrol/navigator')
node('pinspect','patrol inspector','patrol','순찰 PNG 수신·팔레트/드럼 라벨 판독·점검 로그와 경보.','/patrol/inspector')
node('nav2','Nav2 · AMCL · costmaps','patrol','NavigateToPose, /nova_carter 하위 제어·위치 추정 노드 묶음.','/nova_carter/bt_navigator')
node('forklift','Forklift C 주행 노드','motion','Hybrid A* + MPC, 빈 차/적재 속도 분리. 시뮬레이터에서 관절 실행.','/intake_forklift_node','isaacsim/scene/conveyor_diverter/forklift_node.py')
node('plan','로봇팔 경로 계획 노드','motion','ARM #1·#2 궤적 계산 요청/결과.','/intake_plan_node','isaacsim/scene/conveyor_diverter/plan_node.py')
node('isaac','Isaac Sim 5.1 · 물리 60 Hz','sim','intake_line.sh --control ros. 빔·RGB-D·사건 발행, 받은 명령으로 물리 실행. 제염 내부 세척·재측정·합류는 Sim에서 구동.','/intake_sim_link','isaacsim/scene/conveyor_diverter/line_runtime.py')
node('simpatrol','순찰 Sim 연결','sim','주행·선량·마스트 촬영·에어록. 연속 카메라는 꺼져 있고 점검 때 PNG 촬영.','/patrol_sim_link','isaacsim/nova_carter/ros_control.py')
node('db','drum_db_node','data','검사 결과와 공정 상태를 SQLite에 기록. manager의 하위 제어 노드가 아닌 독립 구독자.','/drum_db_node','ros2_ws/src/nuclear_dashboard/nuclear_dashboard/db_node.py')
node('sqlite','drums.db · SQLite','data','반입 검사·드럼·팔레트·오버팩 저장 이력.')
node('dbweb','드럼 DB 웹 · Flask 5000','data','재고·검사 로그·순찰 KG 조회. ROS /patrol/reasoner/alarms는 노드가 실행됐을 때 수신.','','ros2_ws/src/nuclear_dashboard/nuclear_dashboard/web_server.py')
node('kg','순찰 KG · reasoner\n선택 실행','data','nuclear_patrol_kg의 실시간 reasoner. 현재 수집한 ROS 노드 목록에는 없음. 기본 bringup이 자동 실행하지 않음.','/patrol/reasoner','ros2_ws/src/nova_carter/nuclear_patrol_kg/nuclear_patrol_kg/live_node.py',True)
node('kgstore','점검 JSONL · patrol_kg.sqlite','data','inspector 점검 로그를 KG 라이브러리/재생기로 읽고 웹에서 근거·사진·이동 이력 조회.')
E=[]
def edge(a,b,kind,name,note='',views=()):E.append(dict(a=a,b=b,kind=kind,name=name,note=note,views=list(views)))
edge('user','manager','http','HTTP :8090','상태 polling · /api/intake/start, stop · 비상정지·사건 사진',['overview','web'])
edge('manager','monitor','http','/inspection/* → :47615','관제 프록시: HTML·JPEG·SSE',['overview','web'])
edge('manager','conveyor','topic','/intake/manager/line_mode','run·estop·interval·count, transient local',['overview','intake'])
edge('conveyor','manager','topic','/intake/conveyor/{status,drum_status,gate_verdict}','상태·공정·분기 판정',['overview','intake','web'])
edge('manager','bridge','topic','/manager/monitor/*','sim·layout·camera inspection_reply·gate_verdict·cam2/verdict',['overview','web'])
edge('bridge','monitor','tcp','TCP 127.0.0.1:47614','JSON + JPEG, ROS PC 내부 feed',['overview','web'])
for k in ['cam1','entrance']:
 edge('isaac',k,'topic','/intake/'+k+'/{rgb,depth,camera_info}','Image 원본 + CameraInfo',['intake'])
 edge(k,'conveyor','topic','/intake/'+k+'/verdict','DrumVerdict: gate, RGB·shape·label',['intake'])
 edge(k,'manager','topic','/intake/'+k+'/inspection_reply','판정·이상 맵·판독 표시 JPEG를 manager로',['web'])
edge('isaac','cam1','topic','/intake/sim/{captures,manifest,layout}','image_stamp로 촬영 사건과 원본 프레임 매칭',['intake'])
edge('isaac','entrance','topic','/intake/sim/{captures,layout}','라벨 manifest는 cam1 판독에 사용',['intake'])
edge('conveyor','cam2','topic','/intake/cam2/request','픽업 드럼 깊이 측정 요청',['intake'])
edge('cam2','isaac','topic','/intake/sim/cam2/request','한 프레임 촬영',['intake'])
edge('isaac','cam2','topic','/intake/sim/{captures,cam2/depth}','측정 입력',['intake'])
edge('cam2','conveyor','topic','/intake/cam2/verdict','DrumVerdict: pickup',['intake'])
for k in ['arm1','arm2','arm3']:
 edge('conveyor',k,'action','/intake/'+k+'/task','IntakeArmTask: '+{'arm1':'palletize / exchange','arm2':'overpack','arm3':'fasten'}[k],['intake'])
 edge(k,'isaac','topic','/intake/sim/'+k+'/job','작업 명령',['intake'])
 edge('isaac',k,'topic','/intake/sim/'+k+'/{events,state}','진행·결과·현재 상태',['intake'])
edge('isaac','conveyor','topic','/intake/sim/{beams,drums,units,actuators,seal}','60 Hz 물리 스텝의 빔·공정 사건, decon_entered/rejoined 포함',['overview','intake'])
edge('conveyor','isaac','topic','/intake/sim/{line_cmd,routes}','벨트·분기·터널·레인 지령과 판정 경로',['overview','intake'])
edge('conveyor','isaac','service','/intake/sim/feed','std_srvs/Trigger 투입 요청',['intake'])
edge('isaac','manager','topic','/intake/sim/{monitor,layout}','검사 사진·실시간 JPEG·공정 이벤트',['web'])
edge('isaac','manager','topic','/intake/sim/forklift/{request,layout,events,storage}','저장 임무 요청·차체/경로 정보·적재 장부',['overview','patrol'])
edge('manager','forklift','topic','/intake/sim/forklift/mission','manager가 저장 칸·층을 선택',['overview'])
edge('isaac','forklift','topic','/intake/sim/forklift/{state,layout,mission}','현재 자세·장애물·적재 상태',['intake'])
edge('forklift','isaac','topic','/intake/sim/forklift/{cmd,events}','속도·조향·리프트 지령 / 작업 사건',['overview','intake'])
edge('isaac','plan','topic','/intake/sim/plan/request','로봇팔 궤적 계획 요청',['intake'])
edge('plan','isaac','topic','/intake/sim/plan/result','궤적 계산 결과',['intake'])
edge('manager','patrol','service','/patrol/manager/{start,stop,estop,reset}','순찰 운전·정지·리셋',['overview','patrol'])
edge('manager','patrol','topic','/patrol/manager/{command,slot_manifest}','순찰 명령과 실제 저장 칸·층·일련번호',['patrol'])
edge('patrol','manager','topic','/patrol/manager/{status,alerts,inspection_log} · /vision/patrol_alert','순찰 상태·경보·안전 연동',['overview','patrol'])
edge('patrol','pnav','topic','/patrol/manager/patrol_mode','순찰 모드',['patrol'])
edge('patrol','pinspect','topic','/patrol/manager/inspection_manifest','점검 목록',['patrol'])
edge('pnav','pinspect','service','/patrol/inspection/request ↔ response','실제 토픽 이름은 아래 실행 관측 목록 참조',['patrol'])
edge('pinspect','pnav','topic','/patrol/inspector/response','점검 응답',['patrol'])
edge('pinspect','patrol','topic','/patrol/inspector/{verdict,status}','순찰 점검 판정·현재 상태',['patrol'])
edge('pnav','nav2','action','/nova_carter/navigate_to_pose','NavigateToPose 주행',['patrol'])
edge('nav2','simpatrol','topic','/nova_carter/{cmd_vel,odom,scan,tf,tf_static}','속도 지령과 위치·라이다·좌표계',['patrol'])
edge('patrol','simpatrol','topic','/patrol/sim/{drive_cmd,estop}','주행 허가·watchdog·정지',['patrol'])
edge('pinspect','simpatrol','topic','/patrol/sim/cam/request','viewpoint·tier·pan/pitch 촬영 요청',['patrol'])
edge('simpatrol','pinspect','topic','/patrol/sim/{cam/captures,dose}','PNG base64 포함 점검 사진과 선량',['overview','patrol'])
edge('simpatrol','manager','topic','/patrol/sim/cam/captures','실제 사진 수신·저장 → 같은 viewpoint 사건 스냅샷',['web','patrol'])
edge('manager','simpatrol','topic','/patrol/sim/facility_estop','시설 비상정지 Bool, transient local',['patrol'])
edge('cam1','db','topic','/intake/cam1/verdict','입고 검사·라벨 결과',['data'])
edge('conveyor','db','topic','/intake/conveyor/drum_status','입고·적재·오버팩 공정 이력',['overview','data'])
edge('db','sqlite','file','SQLite 쓰기','drums.db',['overview','data'])
edge('sqlite','dbweb','file','SQLite 조회','재고·검사 로그',['overview','data'])
edge('user','dbweb','http','HTTP :5000','관제 :8090과 별도 DB 화면',['overview','data'])
edge('pinspect','kgstore','file','점검 JSONL·촬영 PNG','ROS PC 점검 기록',['data'])
edge('kgstore','dbweb','file','KG 근거·이력 조회','KG Python 라이브러리와 점검 로그 재생',['data'])
edge('patrol','kg','topic','/patrol/manager/status','선택 실행 reasoner 입력',['data'])
edge('pnav','kg','topic','/patrol/navigator/status','선택 실행 reasoner 입력',['data'])
edge('kg','patrol','topic','/patrol/manager/command','재점검 추천·명령',['data'])
edge('kg','dbweb','topic','/patrol/reasoner/alarms','선택 실행 reasoner 경보',['data'])
# 순찰 연결은 실제 수집된 publisher/subscriber 이름으로 교차 확인하여 잘못된 개략 이름을 교정합니다.
index={r['name']:r for r in live['nodes']}
for e in E:
 if e['a']=='pnav' and e['b']=='pinspect':
  p={x[0] for x in index.get('/patrol/navigator',{}).get('publishers',[])}
  q={x[0] for x in index.get('/patrol/inspector',{}).get('subscribers',[])}
  common=sorted(p&q-{'/rosout','/parameter_events'})
  if common:e.update(kind='topic',name=' · '.join(common),note='navigator가 inspector에 점검 요청')
 for target,key in [('patrol','pnav'),('patrol','pinspect')]:
  if (e['a'],e['b'])==(target,key):
   p={x[0] for x in index.get(N[target]['ros'],{}).get('publishers',[])};q={x[0]for x in index.get(N[key]['ros'],{}).get('subscribers',[])}
   common=sorted(p&q-{'/rosout','/parameter_events'})
   if common:e['name']=' · '.join(common)
colors=dict(web='#b45343',manager='#475569',line='#167e78',patrol='#9d3f75',motion='#8b6914',sim='#45678a',data='#6d56a4')
styles=dict(topic=('#64748b','solid'),action=('#2467a6','bold'),service=('#218456','dashed'),http=('#b45343','dashed'),tcp=('#b45343','dotted'),file=('#8b69a5','dotted'))
views=dict(overview='전체 구성',intake='반입 · 로봇 작업',web='웹 · 이미지 전달',patrol='순찰 · 지게차 연동',data='드럼 DB · 순찰 KG')
metadata={}
for view,title in views.items():
 edges=[(i,e)for i,e in enumerate(E,1)if view in e['views']];ids={e[k]for _,e in edges for k in ['a','b']}
 lines=['digraph G {','graph [rankdir=TB,bgcolor="#ffffff",pad="0.35",nodesep="0.35",ranksep="0.65",fontname="Noto Sans CJK KR",compound=true];','node [shape=box,style="rounded,filled",fillcolor="#ffffff",fontname="Noto Sans CJK KR",fontsize=11,margin="0.16,0.10"];','edge [fontname="Noto Sans CJK KR",fontsize=9,arrowsize=.65];']
 for group in colors:
  sub=[k for k in N if k in ids and N[k]['group']==group]
  if not sub:continue
  labels=dict(web='웹 · 운영자',manager='중앙 관리',line='반입 제어 · 검사 · 로봇',patrol='순찰 ROS',motion='경로 · 주행 계산',sim='시뮬레이션 PC',data='DB · 기록 조회')
  lines+=['subgraph cluster_'+group+' {',f'label={json.dumps(labels[group],ensure_ascii=False)}; color="{colors[group]}"; style="rounded";']
  for k in sub:
   n=N[k];label=n['label'];style='rounded,filled,dashed'if n['optional']else'rounded,filled'
   lines.append(f'{k} [id="n_{k}",label={json.dumps(label,ensure_ascii=False)},color="{colors[group]}",style="{style}"];')
  lines.append('}')
 for i,e in edges:
  color,style=styles[e['kind']];label=f"{i:02d} · "+(e['name'] if view!='overview' else e['kind'].upper())
  if len(label)>66:label=label[:63]+'…'
  constraint = 'true' if (e['a']=='user' and e['b']=='manager') or e['a']=='manager' and e['b'] in ['bridge','conveyor','patrol','forklift'] or e['a'] not in ['isaac','simpatrol'] and e['b'] in ['isaac','simpatrol'] or (e['a'],e['b']) in [('bridge','monitor'),('db','sqlite'),('sqlite','dbweb'),('patrol','pnav'),('patrol','pinspect'),('pnav','nav2'),('conveyor','db')] or e['a']=='conveyor' and e['b'] in ['arm1','arm2','arm3','cam2'] else 'false'
  lines.append(f'{e["a"]} -> {e["b"]} [constraint={constraint},id="e_{i}",color="{color}",fontcolor="{color}",style="{style}",label={json.dumps(label,ensure_ascii=False)}];')
 lines.append('}')
 dot=out/(view+'.dot');dot.write_text('\n'.join(lines));svg=out/(view+'.svg');subprocess.run(['dot','-Tsvg',str(dot),'-o',str(svg)],check=True)
 text=svg.read_text();text=text[text.index('<svg'):];metadata[view]=text
model=dict(nodes=N,edges=E,live=live,views=views)
css='''body{margin:0;background:#f6f5f1;color:#202623;font:15px/1.6 system-ui,"Noto Sans CJK KR",sans-serif}main{max-width:1500px;margin:auto;padding:30px 24px}h1{font-size:30px;margin:6px 0}h2{margin-top:32px}p{max-width:1100px}code{font-size:12px;background:#e9e9e3;padding:2px 4px;border-radius:4px}button,input{font:inherit;border:1px solid #ccc9c0;background:white;border-radius:8px;padding:8px 12px;cursor:pointer}button.on{background:#167e78;color:white;border-color:#167e78}.cards{display:flex;gap:12px;flex-wrap:wrap}.card{background:white;border:1px solid #ddd9d1;border-radius:12px;padding:13px 20px;min-width:180px}.card strong{font-size:23px;display:block}.toolbar{display:flex;gap:8px;flex-wrap:wrap;margin:16px 0}.workspace{display:grid;grid-template-columns:minmax(0,1fr) 330px;gap:16px}.figure{background:white;border:1px solid #ddd9d1;border-radius:12px;overflow:auto;padding:16px;max-height:78vh}.figure svg{width:100%;height:auto;min-width:800px;display:block}.node{cursor:pointer}.dim{opacity:.12}.selected polygon,.selected path{stroke-width:3}aside{padding:18px;background:white;border:1px solid #ddd9d1;border-radius:12px;overflow-wrap:anywhere;max-height:78vh;overflow:auto}aside h3{margin-top:0}aside ul{padding-left:18px;font-size:13px}.muted{color:#667168}table{width:100%;border-collapse:collapse;background:white;font-size:13px}td,th{text-align:left;padding:10px;border-bottom:1px solid #ddd;vertical-align:top}details{margin:12px 0}summary{cursor:pointer}.note{background:#f0ece0;border-left:4px solid #ad8232;padding:12px}.seq{display:grid;grid-template-columns:repeat(auto-fit,minmax(250px,1fr));gap:16px}.seq article{background:white;padding:16px;border:1px solid #ddd;border-radius:12px}.seq li{margin-bottom:10px}.legend span{display:inline-block;margin-right:16px}a{color:#167e78}@media(max-width:950px){.workspace{grid-template-columns:1fr}aside{max-height:none}}@media print{.toolbar,button{display:none}.figure{max-height:none}aside{max-height:none}main{padding:0}}'''
parts=['<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>현재 구성 · 반입 라인 ROS 2 그래프</title><style>'+css+'</style><main>',
'<div class="muted">이전 Claude artifact를 현재 코드·ROS 관측과 대조하여 재작성 · '+html.escape(live['captured_at'])+'</div><h1>반입 · 순찰 · 웹 · 저장 이력의 ROS 2 연결</h1>',
'<p>중앙 manager가 반입 운전·안전·임무를 관리하고, 카메라·로봇·주행 노드가 각 작업을 처리합니다. Isaac Sim은 물리와 촬영을 실행하며 제염 내부 제어도 담당합니다. 웹·SQLite는 ROS 노드와 구분했습니다. 화살표는 데이터·명령 연결이며 DDS의 부모·자식 관계를 뜻하지 않습니다.</p>',
'<div class="cards"><div class="card"><strong>60 Hz</strong>기본 물리 스텝 · 도메인 129</div><div class="card"><strong>'+str(len(live['nodes']))+'개 관측</strong>실행 시점 ROS 노드 · Nav2 포함</div><div class="card"><strong>8090 / 5000</strong>통합 관제 / 드럼 DB 웹</div><div class="card"><strong>원본 RGB-D</strong>영상 토픽 → 카메라 노드 내 판정</div></div>',
'<p class="note">코드 기준: '+subprocess.check_output(['git','rev-parse','--short','HEAD'],text=True,cwd=root).strip()+' + 작업트리 기준. 반입 시작 버튼·제염 이벤트·사건 사진 연결과 원본 라벨 판독을 반영합니다. 선택 실행 KG reasoner는 점선이며 관측 당시 실행 목록에는 없습니다. 실행 노드 목록은 순간 관측으로, 모든 서비스의 정상 동작을 보증하지 않습니다.</p>',
'<div class="toolbar" id="tabs"></div><div class="toolbar"><input id="filter" placeholder="노드·토픽 검색" aria-label="노드·토픽 검색"><button id="reset">선택 해제</button><button id="download">현재 그래프 SVG 저장</button><button onclick="window.print()">인쇄 / PDF</button></div>',
'<div class="legend"><span style="color:#2467a6">━ 액션</span><span style="color:#218456">┄ 서비스</span><span style="color:#64748b">━ 토픽</span><span style="color:#b45343">┄ HTTP / TCP</span><span style="color:#8b69a5">··· 파일 / DB</span></div><div class="workspace"><div class="figure" id="figure"></div><aside id="panel"><h3>노드를 선택하세요</h3>연결선 번호를 아래 표에서 확인할 수 있습니다. 노드를 누르면 관련 연결과 실제 관측 토픽이 표시됩니다.</aside></div>',
'<h2>처리 순서</h2><div class="seq"><article><h3>반입 · 검사</h3><ol><li>웹 / ROS start → manager → line_mode</li><li>conveyor → feed 서비스 → Sim 투입</li><li>Sim RGB-D + captures(image_stamp) → cam1·entrance</li><li>카메라 내부 AnomalyDINO·형상·라벨 판독 → DrumVerdict</li><li>conveyor → routes·line_cmd → 물리 분기</li></ol></article><article><h3>제염 · 로봇 · 저장</h3><ol><li>decon_entered → Sim 내부 세척·재측정</li><li>합격: decon_rejoined → 본선 → Cam2 → arm1/task</li><li>불합격: 터널 → arm2/task → arm3/task</li><li>팔레트/오버팩 반출 요청 → manager 칸·층 배정</li><li>forklift_node → cmd → Sim 운반 → storage 장부</li></ol></article><article><h3>사진 · 관제</h3><ol><li>검사/공정 JPEG → manager relay → monitor_bridge → TCP feed</li><li>브라우저 :8090/inspection/ → monitor HTTP/SSE</li><li>순찰 cam/request → cam/captures(PNG base64)</li><li>inspector 판독·JSONL / manager 사진 보존</li><li>동일 viewpoint 사건 → 실제 사진, 없으면 TELEMETRY_FALLBACK</li></ol></article></div>',
'<h2>연결 계약</h2><p class="muted">그림의 번호와 대응합니다. 아래 목록은 코드 기준 연결이며, 선택한 보기의 연결만 표시합니다.</p><table><thead><tr><th>번호</th><th>송신 → 수신</th><th>종류</th><th>이름 · 의미</th></tr></thead><tbody id="contracts"></tbody></table>',
'<details><summary>관측한 ROS 노드 목록</summary><pre id="live"></pre></details><p class="muted">출처: 이전 Claude artifact ros_graph/index.html · 현재 launch와 ROS 송수신 코드 · 도메인 129의 live_graph.json. 외부 CDN·이미지 라이브러리 없음. 표준 SVG는 각 *.dot에서 Graphviz dot -Tsvg로 생성합니다.</p>']
script='''const MODEL=__MODEL__;const SVG=__SVG__;let active='overview';
const esc=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
function show(view){active=view;document.getElementById('figure').innerHTML=SVG[view];document.querySelectorAll('#tabs button').forEach(b=>b.classList.toggle('on',b.dataset.view===view));document.getElementById('contracts').innerHTML=MODEL.edges.map((e,i)=>e.views.includes(view)?`<tr><td>${i+1}</td><td>${esc(MODEL.nodes[e.a].label)} → ${esc(MODEL.nodes[e.b].label)}</td><td>${esc(e.kind)}</td><td><code>${esc(e.name)}</code><br>${esc(e.note)}</td></tr>`:'').join('');document.querySelectorAll('.node').forEach(n=>{n.setAttribute('tabindex','0');n.setAttribute('role','button');n.onclick=()=>pick(n.id.replace('n_',''));n.onkeydown=e=>{if(e.key==='Enter')n.click()}});}
function pick(id){const n=MODEL.nodes[id];if(!n)return;const edges=MODEL.edges.map((e,i)=>({...e,i:i+1})).filter(e=>e.a===id||e.b===id);const neighbors=new Set([id,...edges.flatMap(e=>[e.a,e.b])]);document.querySelectorAll('.node').forEach(el=>el.classList.toggle('dim',!neighbors.has(el.id.replace('n_',''))));document.querySelectorAll('.edge').forEach(el=>el.classList.toggle('dim',!edges.some(e=>el.id==='e_'+e.i)));const live=MODEL.live.nodes.find(x=>x.name===n.ros);document.getElementById('panel').innerHTML=`<h3>${esc(n.label)}</h3><p>${esc(n.role)}</p><p><code>${esc(n.ros||'ROS 노드가 아닌 구성요소')}</code></p><p>${n.optional?'선택 실행 · 현재 미관측':n.observed?'실행 목록에서 관측':n.ros?'실행 목록에서 미관측':'HTTP/파일 구성요소'}</p><p><code>${esc(n.source)}</code></p><h4>연결</h4><ul>${edges.map(e=>`<li>${e.i}: ${esc(e.name)}<br>${esc(e.note)}</li>`).join('')}</ul>`+(live?`<details><summary>관측 publisher / subscriber</summary><pre style="white-space:pre-wrap;font-size:11px">${esc(JSON.stringify(live,null,2))}</pre></details>`:'');}
Object.entries(MODEL.views).forEach(([id,label])=>{const b=document.createElement('button');b.textContent=label;b.dataset.view=id;b.onclick=()=>show(id);document.getElementById('tabs').append(b)});document.getElementById('reset').onclick=()=>show(active);document.getElementById('filter').oninput=e=>{const q=e.target.value.toLowerCase();if(!q){show(active);return;}const ids=Object.entries(MODEL.nodes).filter(([k,n])=>JSON.stringify(n).toLowerCase().includes(q)).map(([k])=>k);MODEL.edges.forEach(e=>{if(e.name.toLowerCase().includes(q))ids.push(e.a,e.b)});document.querySelectorAll('.node').forEach(el=>el.classList.toggle('dim',!ids.includes(el.id.replace('n_',''))))};document.getElementById('download').onclick=()=>{const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([SVG[active]],{type:'image/svg+xml'}));a.download='ros_'+active+'.svg';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)};document.getElementById('live').textContent=MODEL.live.nodes.map(n=>n.name).join('\\n');show(active);'''
script=script.replace('__MODEL__',json.dumps(model,ensure_ascii=False).replace('</','<\\/')).replace('__SVG__',json.dumps(metadata,ensure_ascii=False).replace('</','<\\/'))
(out/'index.html').write_text('\n'.join(parts)+'<script>'+script+'</script></main></html>')
for f in out.iterdir():
 if f.is_file():shutil.copy2(f,artifact/f.name)
subprocess.run(['dot','-Tpng','-Gdpi=140',str(out/'overview.dot'),'-o',str(artifact/'overview.png')],check=True)
(artifact/'model.json').write_text(json.dumps(model,ensure_ascii=False,indent=2))
print('Created',len(N),'components',len(E),'contracts',len(views),'views',len(live['nodes']),'observed nodes')
