"""record_app.py — 명령 만들기, 입력 검사, 녹화 상태, 웹 시작→정지→저장 (가짜 카메라)."""
from __future__ import annotations

import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request

import pytest

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(APP, "backend"), os.path.join(APP, "robot")]

import record_app as ra  # noqa: E402


@pytest.fixture
def rec_dir(tmp_path, monkeypatch):
    d = tmp_path / "rec"
    monkeypatch.setattr(ra, "RECORD_DIR", str(d))
    monkeypatch.setenv("WXAI_LIVE_DIR", str(tmp_path / "live"))
    return d


def test_build_command_record(rec_dir):
    cmd = ra.build_command("record", {"arm_ip": "192.168.1.105", "size": "1280x720", "fps": 30, "segment_min": 10})
    assert cmd[0] == sys.executable and cmd[1].endswith("wrist_record.py")
    assert cmd[cmd.index("--arm_ip") + 1] == "192.168.1.105"
    assert cmd[cmd.index("--width") + 1] == "1280" and cmd[cmd.index("--height") + 1] == "720"
    assert cmd[cmd.index("--fps") + 1] == "30" and cmd[cmd.index("--segment-min") + 1] == "10"
    assert cmd[cmd.index("--out") + 1] == str(rec_dir)
    assert cmd[cmd.index("--stop-file") + 1] == ra.stop_file()


def test_build_command_preview():
    cmd = ra.build_command("preview", {})
    assert "--preview" in cmd and "--out" not in cmd


@pytest.mark.parametrize("kind,opts", [("record", {"arm_ip": "192.168.1.300"}), ("record", {"arm_ip": "1.2.3; rm -rf /"}),
                                       ("record", {"size": "999x1"}), ("record", {"fps": 7}),
                                       ("record", {"segment_min": 0}), ("run", {}), ("teleop", {})])
def test_build_command_rejects(kind, opts):
    with pytest.raises(ValueError):
        ra.build_command(kind, opts)


def test_record_status_reads_sessions(tmp_path):
    (tmp_path / "record_status.json").write_text(json.dumps({"recording": False, "frames": 30}), encoding="utf-8")
    for name, reason, serial in (("20261117_090000", "정지", "MOCK"), ("20261117_100000", "디스크 부족", "123")):
        d = tmp_path / name
        d.mkdir()
        (d / "seg_000_090000.mp4").write_bytes(b"x" * 1000)
        (d / "session.json").write_text(json.dumps({"frames": 900, "fps": 15, "segments": ["seg_000_090000"],
                                                    "end_reason": reason, "ended": "x", "camera_serial": serial}),
                                        encoding="utf-8")
    st = ra.record_status(str(tmp_path))
    assert st["status"]["frames"] == 30
    assert [s["name"] for s in st["sessions"]] == ["20261117_100000", "20261117_090000"]
    assert st["sessions"][1]["mock"] is True and st["sessions"][0]["bytes"] >= 1000


def test_find_camera_mock(monkeypatch):
    monkeypatch.setenv("WXAI_RECORD_MOCK", "1")
    assert ra.find_camera()[0]["id"] == "mock"


def test_pid_alive_self_and_dead():
    assert ra.pid_alive(os.getpid()) is True
    assert ra.pid_alive(0) is False


def _post(port, path, body):
    req = urllib.request.Request("http://127.0.0.1:%d%s" % (port, path), data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read())


def _get(port, path):
    with urllib.request.urlopen("http://127.0.0.1:%d%s" % (port, path), timeout=20) as r:
        return json.loads(r.read())


def test_web_record_start_stop_saves(rec_dir, tmp_path, monkeypatch):
    """웹 시작 → 정지 → 마지막 파일까지 저장 (가짜 카메라, 실제 프로세스)."""
    monkeypatch.setenv("WXAI_RECORD_MOCK", "1")
    monkeypatch.setattr(ra, "_CONTROL", ra.JobManager(web_dir=str(tmp_path / "web")))
    server = ra.ThreadingHTTPServer(("127.0.0.1", 0), ra.Handler)
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        page = urllib.request.urlopen("http://127.0.0.1:%d/" % port, timeout=10).read().decode("utf-8")
        assert "WXAI 손목 카메라 녹화" in page
        assert _post(port, "/api/start", {"kind": "run"})["ok"] is False
        r = _post(port, "/api/start", {"kind": "record", "opts": {"arm_ip": "127.0.0.1", "size": "640x360",
                                                                   "fps": 10, "segment_min": 1}})
        assert r["ok"], r
        assert _post(port, "/api/start", {"kind": "record", "opts": {}})["ok"] is False   # 두 번은 안 됨
        deadline, st = time.time() + 30, {}
        while time.time() < deadline:
            st = _get(port, "/api/status?ip=127.0.0.1")
            if ((st["record"] or {}).get("status") or {}).get("frames", 0) >= 10:
                break
            time.sleep(0.3)
        assert st["record"]["status"]["frames"] >= 10, st["console"]
        assert st["mock"] is True and st["camera"] and st["job"]["kind"] == "record"
        assert _post(port, "/api/stop", {})["ok"]
        deadline = time.time() + 20
        while time.time() < deadline and _get(port, "/api/status")["job"]:
            time.sleep(0.3)
        st = _get(port, "/api/status")
        assert st["job"] is None and st["last"]["code"] == 0, st["console"]
        sess = st["record"]["sessions"][0]
        assert sess["end_reason"] == "정지" and sess["segments"] == 1 and sess["frames"] >= 10 and sess["mock"]
        assert sess["arm_ip"] == "127.0.0.1"
        files = os.listdir(rec_dir / sess["name"])
        assert any(f.endswith(".mp4") for f in files) and any(f.endswith(".csv") for f in files)
    finally:
        server.shutdown()


def test_live_jpg_serves_latest_frame_and_marks_viewer(rec_dir, tmp_path):
    """웹 화면은 /api/live.jpg 를 계속 다시 요청한다 — 사진이 없으면 404, 있으면 그 사진 + want 갱신."""
    live = tmp_path / "live"
    server = ra.ThreadingHTTPServer(("127.0.0.1", 0), ra.Handler)
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = "http://127.0.0.1:%d/api/live.jpg" % port
    try:
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(url, timeout=10)
        assert e.value.code == 404
        assert (live / "want").exists()
        (live / "color.jpg").write_bytes(b"\xff\xd8fakejpg\xff\xd9")
        with urllib.request.urlopen(url, timeout=10) as r:
            assert r.headers["Content-Type"] == "image/jpeg" and r.read() == b"\xff\xd8fakejpg\xff\xd9"
        page = urllib.request.urlopen("http://127.0.0.1:%d/" % port, timeout=10).read().decode("utf-8")
        assert "/api/live.jpg" in page and "/api/live.mjpg" not in page
    finally:
        server.shutdown()


def test_handeye_start_checks_square_size():
    """보정 촬영: 칸 크기가 없거나 이상하면 팔에 아무것도 묻기 전에 거절 (2026-11-26)."""
    for bad in (None, "abc", 0, 250):
        with pytest.raises(ValueError):
            ra._CALIB.start("anchor/G1A", bad)
    assert not ra._CALIB.running()


def test_measure_start_checks_inputs():
    """위치 재기: 크기가 이상하면 팔에 묻기 전에 거절 (둘 다 비우면 사진만 찍는 클릭 재기라 허용)."""
    for sq, mk in ((54, None), (None, 1), (None, "x")):
        with pytest.raises(ValueError):
            ra._MEASURE.start(sq, mk)
    assert not ra._MEASURE.running()


def test_measure_clicks_uses_last_photo(tmp_path):
    """클릭 재기: 사진 없으면 거절, 있으면 4점 → 로봇 좌표·clicks.jpg/json 저장, 작업면 z 기억."""
    import numpy as np
    import handeye

    job = ra.MeasureJob()
    with pytest.raises(RuntimeError):
        job.clicks([[1, 1]] * 4, -20)
    q = np.array([-0.22068, 1.11639, 0.64984, -1.06451, 0.00744, -0.12837])
    K = np.array([[430.0, 0, 424], [0, 430.0, 240], [0, 0, 1]])
    job._last = {"img": np.zeros((480, 848, 3), np.uint8), "K": K, "dist": np.zeros(5), "q": q,
                 "X": handeye.doc_X(), "out": str(tmp_path)}
    with pytest.raises(ValueError):
        job.clicks([[1, 1]] * 3, -20)
    c = job.clicks([[300, 150], [550, 150], [300, 350], [550, 350]], -20)
    assert len(c["corners_mm"]) == 4 and all(abs(p[2] + 20) < 1e-6 for p in c["corners_mm"])
    assert (tmp_path / "clicks.jpg").exists() and (tmp_path / "clicks.json").exists()
    assert job.status()["plane_z_mm"] == -20 and "중심" in job.status()["click_text"]
