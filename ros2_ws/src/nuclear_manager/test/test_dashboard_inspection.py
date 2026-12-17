"""실제 모니터 서버의 영상·SSE를 관제 포트 하나로 제공하는 통합 검사."""
import http.client
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'isaacsim' / 'scene'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from monitoring.drum_board import DrumBoard
from monitoring.monitor_server import MonitorServer
from nuclear_manager.dashboard_server import DashboardServer


def get(port, path):
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
    conn.request('GET', path)
    response = conn.getresponse()
    body = response.read()
    conn.close()
    return response.status, body


@pytest.fixture
def integrated():
    board = DrumBoard()
    monitor = MonitorServer(board, http_host='127.0.0.1', http_port=0, feed_host=None, feed_port=0).start()
    dashboard = DashboardServer('127.0.0.1', 0, lambda: {}, *([lambda *args: (True, '')] * 5),
                                inspection_port=monitor.http_address[1])
    dashboard.start()
    yield dashboard._server.server_address[1], board
    monitor.stop()
    dashboard.stop()


def test_inspection_images_assets_state_and_sse_share_dashboard_origin(integrated):
    port, board = integrated
    image = b'\xff\xd8test-jpeg\xff\xd9'
    board.apply(dict(type='run', run_id='integration'))
    board.apply(dict(type='live', camera='cam1', t=1.5), image)
    status, html = get(port, '/')
    assert status == 200 and b'/inspection/#' in html
    assert get(port, '/inspection/')[0] == 200
    assert b'href="style.css"' in get(port, '/inspection/')[1]
    assert b'MONITOR_BASE' in get(port, '/inspection/app.js')[1]
    assert get(port, '/inspection/style.css')[0] == 200
    assert get(port, '/inspection/live/cam1.jpg?v=1') == (200, image)
    status, body = get(port, '/inspection/api/state')
    assert status == 200 and json.loads(body)['live'][0]['camera'] == 'cam1'
    stream = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
    stream.request('GET', '/inspection/events')
    response = stream.getresponse()
    assert response.status == 200
    assert response.readline().strip() == b'event: state'
    assert b'cam1' in response.readline()
    response.close()
    stream.close()
    assert get(port, '/inspection/../../etc/passwd')[0] == 404


def test_inspection_unavailable_has_clear_retry_page(integrated):
    port, _ = integrated
    # 검사 서버가 아직 시작하지 않았을 때도 관제 서버는 계속 응답합니다.
    # fixture의 서버 포트 대신 닫힌 로컬 포트를 사용합니다.
    import socket
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        closed_port = sock.getsockname()[1]
    dashboard = DashboardServer('127.0.0.1', 0, lambda: {}, *([lambda *args: (True, '')] * 5), inspection_port=closed_port)
    dashboard.start()
    try:
        local = dashboard._server.server_address[1]
        status, body = get(local, '/inspection/')
        assert status == 503 and '검사 모니터 연결 대기'.encode() in body
        assert get(local, '/api/status') == (200, b'{}')
    finally:
        dashboard.stop()


def test_remote_patrol_snapshot_is_saved_on_dashboard_pc(tmp_path):
    """시뮬레이션 PC에만 존재하는 경로여도 이미지 바이트로 관제에서 조회합니다."""
    import base64
    import threading
    from types import SimpleNamespace
    pytest.importorskip('rclpy')
    from nuclear_manager.manager_node import NuclearManagerNode

    image = b'\x89PNG\r\n\x1a\nremote-image'
    receiver = SimpleNamespace(_facility_snapshot_dir=tmp_path, _state_lock=threading.Lock(), _facility_snapshots=[])
    message = SimpleNamespace(data=json.dumps(dict(path='/sim_pc_only/patrol.png', reason='inspection',
        png_base64=base64.b64encode(image).decode('ascii'))))
    NuclearManagerNode._on_facility_snapshot_saved(receiver, message)
    assert (tmp_path / 'patrol.png').read_bytes() == image
    assert receiver._facility_snapshots[0]['filename'] == 'patrol.png'
    assert NuclearManagerNode.get_facility_snapshot_bytes(receiver, 'patrol.png') == image


def test_web_intake_controls_follow_ros_rules_and_operator_permissions():
    import threading
    from types import SimpleNamespace
    from nuclear_manager.intake_link import IntakeLink, LineControl

    latched = [False]
    link = SimpleNamespace(_lock=threading.RLock(), line=LineControl(run=False), facility_latched=lambda: latched[0],
                           _publish_mode=lambda: None, log=SimpleNamespace(info=lambda text: None))
    calls = []
    def control(running, operator):
        calls.append((running, operator))
        return IntakeLink.set_running(link, running)
    dashboard = DashboardServer('127.0.0.1', 0, lambda: {}, *([lambda *args: (True, '')] * 5), intake_control_cb=control)
    dashboard.start()
    port = dashboard._server.server_address[1]
    def post(action, body):
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
        conn.request('POST', '/api/intake/'+action, json.dumps(body), {'Content-Type': 'application/json'})
        response = conn.getresponse()
        status, data = response.status, json.loads(response.read())
        conn.close()
        return status, data
    try:
        assert post('start', {})[0] == 403
        assert post('start', {'emp_id': '40001'})[0] == 403
        assert not calls and not link.line.run
        operator = {'emp_id': '30001', 'operator_id': '30001 박운전'}
        assert post('start', operator)[0] == 200 and link.line.run
        assert calls[-1] == (True, '30001 박운전')
        assert post('stop', operator)[0] == 200 and not link.line.run
        latched[0] = True
        status, result = post('start', operator)
        assert status == 409 and not result['ok'] and not link.line.run
        html = get(port, '/')[1].decode()
        assert '반입 시작' in html and '투입 중지' in html and 'intakeRunState' in html
    finally:
        dashboard.stop()


def test_incident_uses_same_viewpoint_photo_instead_of_telemetry_fallback(tmp_path):
    import base64
    import io
    import threading
    import time
    from types import SimpleNamespace
    from PIL import Image
    pytest.importorskip('rclpy')
    from nuclear_manager.manager_node import NuclearManagerNode

    obj = SimpleNamespace(_facility_snapshot_dir=tmp_path, snapshots_dir=tmp_path,
        _state_lock=threading.RLock(), _facility_snapshots=[], _incident_seq=0,
        incident_log_path=tmp_path/'incidents.jsonl',
        safety_engine=SimpleNamespace(attach_latest_alert_snapshot=lambda *args: None),
        get_dashboard_snapshot=lambda: {'robots': {'patrol_status': {}}},
        get_latest_camera_jpeg=lambda: None,
        _render_telemetry_snapshot_jpeg=lambda *args: b'fallback')
    obj.get_patrol_incident_photo = lambda summary: NuclearManagerNode.get_patrol_incident_photo(obj, summary)
    for view, color in [('B1_REAR', 'red'), ('A2_REAR', 'blue')]:
        buffer = io.BytesIO()
        Image.new('RGB', (10, 10), color).save(buffer, format='PNG')
        msg = SimpleNamespace(data=json.dumps({'path': f'/other_pc/{view}.png', 'viewpoint': view,
            'png_base64': base64.b64encode(buffer.getvalue()).decode('ascii')}))
        NuclearManagerNode._on_facility_snapshot_saved(obj, msg)
    filename = NuclearManagerNode.capture_incident_snapshot(obj, 'MISSING_PALLET', 'HIGH', 'B', '[INSPECT] B1_REAR: 경보')
    record = json.loads(obj.incident_log_path.read_text())
    assert record['snapshot_source'] == 'PATROL_INSPECTION'
    assert record['snapshot_viewpoint'] == 'B1_REAR'
    with Image.open(tmp_path/filename) as image:
        r,g,b = image.getpixel((5,5))
        assert r > 200 and b < 30
    assert obj.get_patrol_incident_photo('[INSPECT] Q1_FRONT: 경보') == (None, {})
    obj._facility_snapshots[0]['received_at'] = time.monotonic()-121
    assert obj.get_patrol_incident_photo('[INSPECT] B1_REAR: 경보') == (None, {})
