"""반입 라인의 순찰 Nova Carter 에서 쓰지 않는 일을 재생 전에 덜어냅니다 (세션 레이어, 재생용 USD 는 그대로).

Kit 프로파일러 (2026-12-16, 24 프레임/초) 에서 Carter 몫으로 메인 스레드가 프레임마다 쓰던 것:
  TF 그래프 (transform_tree_odometry)   tf_tree_base_link_to_sensors 2.6 ms (센서 프레임 20 여 개) + tf_tree_base_link_to_chassis
                                        2.3 ms (관절 트리 전체) + ros2_qos_profile 파이썬 노드 0.7 ms
  IMU 센서 5 개 (차체 1 + Hawk 4)        읽는 그래프는 prune_unused_carter_sensors 가 이미 끔. 그래도 isaacsim.sensors.physics 는
                                        IMU prim 이 하나라도 있으면 재생 때 그 부모 (chassis_link) 의 강체 뷰를 만들고 물리 스텝마다
                                        속도를 읽습니다 (PluginInterface.cpp onPhysicsStep: getVelocities, GPU 뷰면 cudaStreamSynchronize).
                                        물리 스텝 12 번마다 RTX 라이다 스캔이 끝난 직후 이 자리에서 31 ~ 35 ms 멈췄고, enabled=False 로는
                                        뷰가 그대로라 멈춤도 그대로였습니다 (2026-12-16 20:22 실행)

덜어내는 것:
  1. tf_tree_base_link_to_sensors · tf_tree_base_link_to_chassis 를 정적 TF (/nova_carter/tf_static, transient local) 로
     STATIC_TF_EVERY 틱마다 한 번만 냅니다. 둘 다 base_link 에 붙어 움직이지 않는 프레임이라 tf2 에는 같습니다 (바퀴 · 캐스터
     관절 각도는 멈춘 값으로 보이지만 Nav2 와 반입 노드는 쓰지 않음, ros_contract.yaml: odom -> base_link -> front_2d_lidar).
     odom -> base_link (ros2_publish_raw_transform_tree) 와 /nova_carter/odom 은 그대로 프레임마다 냅니다.
  2. ros2_qos_profile 을 떼어 냅니다. 이 그래프의 프로필은 "Default for publishers/subscribers" (reliable, depth 10) 이라
     qosProfile 을 비운 발행자의 기본값 (queueSize 10, reliable) 과 같습니다.
  3. Carter 의 IsaacImuSensor · IsaacContactSensor prim 을 비활성 (SetActive(False)) 으로 둡니다. Fabric 에서 빠지므로 재생할 때
     강체 뷰를 만들지 않습니다. tf_tree_base_link_to_sensors 의 대상에서도 뺍니다 (IMU 프레임은 아무도 쓰지 않음).

INTAKE_PATROL_TRIM = on (기본) | off.
"""
from __future__ import annotations

import os
from typing import Callable, Dict, List, Optional

TRIM_ENV = "INTAKE_PATROL_TRIM"
TF_GRAPH_REL = "transform_tree_odometry"
TICK_NODE = "on_playback_tick"
STATIC_TF_NODES = ("tf_tree_base_link_to_sensors", "tf_tree_base_link_to_chassis")
QOS_NODE = "ros2_qos_profile"
QOS_USERS = ("ros2_publish_raw_transform_tree", "ros2_publish_odometry") + STATIC_TF_NODES
GATE_NODE = "static_tf_gate"
GATE_TYPE = "isaacsim.core.nodes.IsaacSimulationGate"
STATIC_TF_EVERY = 60                    # 틱 (프레임). 반입 라인 25 프레임/초 남짓이면 2 ~ 3 초에 한 번
SENSOR_TYPES = ("IsaacImuSensor", "IsaacContactSensor")


def trim_mode(text: Optional[str] = None) -> bool:
    """INTAKE_PATROL_TRIM 값 -> 켬 (기본) | 끔."""
    raw = (os.environ.get(TRIM_ENV, "") if text is None else str(text)).strip().lower()
    if raw in ("", "1", "on", "true", "yes"):
        return True
    if raw in ("0", "off", "false", "no"):
        return False
    raise ValueError(f"{TRIM_ENV} 는 on 또는 off 입니다: {raw!r}")


def plan_tf_edits(graph_path: str, present: Dict[str, bool], every: int = STATIC_TF_EVERY,
                  sensor_targets: Optional[List[str]] = None) -> Dict[str, list]:
    """og.Controller.edit 에 넣을 내용 (Isaac Sim 없이 확인할 수 있게 따로 둠).

    present: 그래프 안 노드 이름 -> 있음 (활성). sensor_targets: 주면 tf_tree_base_link_to_sensors 의 대상을 이 경로들로.
    돌려주는 것: create · connect · disconnect · set.
    """
    if int(every) < 1:
        raise ValueError(f"every 는 1 이상입니다: {every}")
    tick = f"{graph_path}/{TICK_NODE}.outputs:tick"
    tf_nodes = [name for name in STATIC_TF_NODES if present.get(name)]
    qos_users = [name for name in QOS_USERS if present.get(name)] if present.get(QOS_NODE) else []
    plan: Dict[str, list] = dict(disconnect=[], create=[], connect=[], set=[])
    if tf_nodes and present.get(TICK_NODE):
        plan["disconnect"] += [(tick, f"{graph_path}/{name}.inputs:execIn") for name in tf_nodes]
        plan["create"].append((GATE_NODE, GATE_TYPE))
        plan["connect"].append((tick, f"{graph_path}/{GATE_NODE}.inputs:execIn"))
        plan["connect"] += [(f"{graph_path}/{GATE_NODE}.outputs:execOut", f"{graph_path}/{name}.inputs:execIn") for name in tf_nodes]
        plan["set"].append((f"{graph_path}/{GATE_NODE}.inputs:step", int(every)))
        for name in tf_nodes:
            plan["set"] += [(f"{graph_path}/{name}.inputs:staticPublisher", True), (f"{graph_path}/{name}.inputs:topicName", "tf_static")]
    if sensor_targets and present.get(STATIC_TF_NODES[0]):
        plan["set"].append((f"{graph_path}/{STATIC_TF_NODES[0]}.inputs:targetPrims", [str(t) for t in sensor_targets]))
    for name in qos_users:
        plan["disconnect"].append((f"{graph_path}/{QOS_NODE}.outputs:qosProfile", f"{graph_path}/{name}.inputs:qosProfile"))
        plan["set"].append((f"{graph_path}/{name}.inputs:qosProfile", ""))
    return plan


def _graph_nodes(stage, graph_path: str) -> Dict[str, bool]:
    names = (TICK_NODE, QOS_NODE) + QOS_USERS
    out = {}
    for name in names:
        prim = stage.GetPrimAtPath(f"{graph_path}/{name}")
        out[name] = bool(prim and prim.IsValid() and prim.IsActive())
    return out


def _connected(stage, src: str, dst: str) -> bool:
    from pxr import Sdf

    node, attr = dst.rsplit(".", 1)
    prim = stage.GetPrimAtPath(node)
    a = prim.GetAttribute(attr) if prim else None
    return bool(a) and Sdf.Path(src) in a.GetConnections()


def _check(og, graph_path: str, plan: Dict[str, list]) -> Optional[str]:
    """edit 전에 그래프 · 노드 · 속성 · 게이트 노드 종류가 다 있는지. 문제가 있으면 그 설명 (그러면 아무것도 바꾸지 않음)."""
    graph = og.get_graph_by_path(graph_path)
    if graph is None or not graph.is_valid():
        return f"OmniGraph 에 {graph_path} 가 올라와 있지 않음"
    if plan["create"] and GATE_TYPE not in og.get_registered_nodes():
        return f"{GATE_TYPE} 노드 종류가 없음"
    for path in [p for pair in plan["disconnect"] + plan["connect"] for p in pair] + [p for p, _ in plan["set"]]:
        node_path, attr = path.rsplit(".", 1)
        if node_path.endswith(f"/{GATE_NODE}"):
            continue
        node = og.get_node_by_path(node_path)
        if node is None or not node.is_valid() or not node.get_attribute_exists(attr):
            return f"{node_path} 에 {attr} 가 없음"
    return None


def keep_targets(targets: List[str], drop: List[str]) -> List[str]:
    """targets 에서 drop 의 경로 (또는 그 아래) 를 뺀 것."""
    def dropped(path: str) -> bool:
        return any(path == d or path.startswith(d.rstrip("/") + "/") for d in drop)

    return [t for t in targets if not dropped(str(t))]


def throttle_tf(stage, robot_prim_root: str, every: int = STATIC_TF_EVERY, drop: List[str] = ()) -> List[str]:
    """TF 그래프를 정적 TF + 게이트로, QoS 노드를 떼어 냅니다 (edit 한 번). drop 의 prim 은 센서 TF 대상에서 뺍니다.
    바꾼 것을 돌려줍니다. 이미 바꿨으면 (게이트가 있으면) 건너뜁니다. 미리 확인해서 맞지 않으면 아무것도 바꾸지 않고 RuntimeError."""
    import omni.graph.core as og
    import usdrt.Sdf

    graph_path = f"{robot_prim_root}/{TF_GRAPH_REL}"
    if not stage.GetPrimAtPath(graph_path) or stage.GetPrimAtPath(f"{graph_path}/{GATE_NODE}"):
        return []
    present = _graph_nodes(stage, graph_path)
    targets = None
    rel = stage.GetPrimAtPath(f"{graph_path}/{STATIC_TF_NODES[0]}").GetRelationship("inputs:targetPrims") if present.get(STATIC_TF_NODES[0]) else None
    old: List[str] = []
    if rel and drop:
        old = [str(t) for t in rel.GetTargets()]
        new = keep_targets(old, list(drop))
        if new and len(new) < len(old):
            targets = new
    plan = plan_tf_edits(graph_path, present, every, targets)
    plan["disconnect"] = [(src, dst) for src, dst in plan["disconnect"] if _connected(stage, src, dst)]
    problem = _check(og, graph_path, plan)
    if problem:
        raise RuntimeError(problem)
    plan["set"] = [(attr, [usdrt.Sdf.Path(p) for p in value] if isinstance(value, list) else value) for attr, value in plan["set"]]
    keys = og.Controller.Keys
    # 한 번에: 게이트를 만들고 잇고 (실행 입력은 여러 개를 받으므로 잠깐 겹쳐도 됨) 옛 연결을 떼고 값을 바꿉니다
    edits = {key: plan[name] for key, name in ((keys.CREATE_NODES, "create"), (keys.CONNECT, "connect"),
                                                (keys.DISCONNECT, "disconnect"), (keys.SET_VALUES, "set")) if plan[name]}
    if edits:
        og.Controller.edit(graph_path, edits)
    done = []
    if plan["create"]:
        done.append(f"정적 TF {every} 틱마다 (" + ", ".join(n for n in STATIC_TF_NODES if present.get(n)) + ")")
    if targets is not None:
        done.append(f"센서 TF 대상 {len(old)} -> {len(targets)} (IMU 뺌)")
    qos = sum(1 for src, _ in plan["disconnect"] if src.endswith(".outputs:qosProfile"))
    if qos:
        done.append(f"QoS 노드 뗌 ({qos} 곳)")
    return done


def find_sensors(stage, robot_prim_root: str) -> Dict[str, List[str]]:
    """Carter 아래 IMU · 접촉 센서 prim. {"found": [...], "skipped": [...] (인스턴스 프록시라 바꿀 수 없음)}."""
    from pxr import Usd

    out: Dict[str, List[str]] = dict(found=[], skipped=[])
    root = stage.GetPrimAtPath(robot_prim_root)
    if not root:
        return out
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)):
        if prim.GetTypeName() in SENSOR_TYPES:
            out["skipped" if prim.IsInstanceProxy() else "found"].append(str(prim.GetPath()))
    return out


def deactivate(stage, paths: List[str]) -> int:
    """prim 들을 비활성으로 (지금 편집 대상 레이어에). 바꾼 수."""
    n = 0
    for path in paths:
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsActive():
            prim.SetActive(False)
            n += 1
    return n


def prepare(stage, notify: Callable[[str], None] = print) -> Optional[Dict]:
    """재생을 누르기 전에 (open_intake_line.py): 순찰 Carter 가 있고 INTAKE_PATROL 이 off 가 아니며 INTAKE_PATROL_TRIM 이
    켜져 있으면 덜어냅니다 (세션 레이어). 바꾼 것 요약, 하지 않았으면 None. 실패하면 경고만 하고 원래 그래프로 돕니다."""
    from nova_carter import intake_patrol

    try:
        if not trim_mode() or intake_patrol.patrol_mode() == "off" or not intake_patrol.present(stage):
            return None
        from pxr import Usd

        root = intake_patrol.CARTER_PATH
        sensors = find_sensors(stage, root)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            tf = throttle_tf(stage, root, drop=sensors["found"])         # TF 대상에서 먼저 빼고
            off = deactivate(stage, sensors["found"])                     # 그다음 prim 을 끔
        notify(f"[intake] 순찰 Carter 덜어내기 ({TRIM_ENV}=off 로 끔): TF {'; '.join(tf) if tf else '그대로'} | "
               f"IMU · 접촉 센서 {off} 개 비활성 (재생 때 강체 뷰 · 스텝마다 속도 읽기 없음)"
               + (f", 인스턴스라 못 끈 것 {len(sensors['skipped'])} 개" if sensors["skipped"] else ""))
        return dict(tf=tf, sensors=sensors, deactivated=off)
    except Exception as exc:
        notify(f"[intake] 경고: 순찰 Carter 덜어내기를 못 해 원래 그래프로 돕니다 ({exc!r})")
        return None
