"""Isaac Sim 이 다른 PC 일 때 촬영 사진을 메시지 (png_base64) 에서 꺼내 쓰는지 (inspector_engine.localize_capture)."""

import base64

from nuclear_fleet_nav.inspector_engine import PNG_MAGIC, localize_capture

PNG = PNG_MAGIC + b"\x00" * 32


def test_remote_capture_is_saved_locally_and_path_rewritten(tmp_path):
    remote = "/elsewhere/isaacsim/nova_carter/artifacts/intake_snapshots/patrol_A1_REAR_1.png"
    data = {"request_id": "r1", "path": remote, "png_base64": base64.b64encode(PNG).decode("ascii"), "ambient_dose_msvh": 0.08}
    out = localize_capture(data, tmp_path / "captures")
    assert out["path"] == str(tmp_path / "captures" / "patrol_A1_REAR_1.png")
    assert (tmp_path / "captures" / "patrol_A1_REAR_1.png").read_bytes() == PNG
    assert out["sim_path"] == remote and out["ambient_dose_msvh"] == 0.08
    assert "png_base64" not in out


def test_same_pc_capture_keeps_its_path(tmp_path):
    local = tmp_path / "patrol_B1_FRONT_1.png"
    local.write_bytes(PNG)
    out = localize_capture({"path": str(local), "png_base64": base64.b64encode(PNG).decode("ascii")}, tmp_path / "captures")
    assert out == {"path": str(local)}
    assert not (tmp_path / "captures").exists()


def test_bad_payload_keeps_remote_path_and_reports(tmp_path):
    out = localize_capture({"path": "/elsewhere/x.png", "png_base64": base64.b64encode(b"not a png").decode("ascii")}, tmp_path)
    assert out["path"] == "/elsewhere/x.png" and "image_error" in out
    assert localize_capture({"path": "/elsewhere/y.png"}, tmp_path) == {"path": "/elsewhere/y.png"}
