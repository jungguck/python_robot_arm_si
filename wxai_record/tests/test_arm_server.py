"""arm_server.py — 가짜 팔로 안전 규칙(연결해도 안 움직임, 조그 한도, 한계 자르기, 이동 중 거부, 멈춤, 접고 끊기)과
record_app 연동(팔 명령 전달, 녹화 중 joints.csv) 확인."""
from __future__ import annotations

import csv
import json
import math
import os
import sys
import threading
import time

import pytest

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(APP, "backend"), os.path.join(APP, "robot")]

import arm_server as asv  # noqa: E402
import fake_arms  # noqa: E402
import record_app as ra  # noqa: E402


@pytest.fixture
def arm(monkeypatch):
    monkeypatch.setattr(asv, "MIN_MOVE_S", 0.2)
    return asv.Arm(fake_arms.FakeTA)


def test_connect_does_not_move(arm):
    arm.d = None
    st = arm.connect("192.168.1.103")
    assert st["connected"] and st["joints"] == [0.0] * 7 and not st["busy"]
    with pytest.raises(RuntimeError):
        arm.connect("192.168.1.103")


def test_connect_bad_ip_and_failure(arm):
    with pytest.raises(ValueError):
        arm.connect("1.2.3")
    with pytest.raises(RuntimeError, match="연결 실패"):
        arm.connect("192.168.1.0")
    assert not arm.connected()


def test_jog_limits_and_busy(arm):
    arm.connect("192.168.1.103")
    with pytest.raises(ValueError):
        arm.jog(0, 31)
    with pytest.raises(ValueError):
        arm.jog(6, 5)
    r = arm.jog(1, 10)
    assert math.isclose(r["goal"][1], math.radians(10)) and r["time"] >= asv.MIN_MOVE_S
    with pytest.raises(RuntimeError, match="움직이는 중"):
        arm.jog(1, 10)
    arm.halt()                      # 멈춤은 이동 중에도 받음
    time.sleep(0.35)
    arm.jog(2, -5)                  # 한계(0~2.3) 밖 → 잘림
    assert arm.log[-1].endswith("관절 한계로 잘림: 2") or "잘림" in arm.msg


def test_move_time_speed_limit():
    assert asv.move_time([0.0] * 7, [0.0] * 7) == asv.MIN_MOVE_S
    assert math.isclose(asv.move_time([0.0] * 7, [3.0] + [0.0] * 6), 3.0 / asv.MAX_SPEED_RAD_S)


def test_pose_keeps_gripper_and_disconnect_folds(arm):
    arm.connect("192.168.1.103")
    arm.grip(0.04)
    time.sleep(0.25)
    r = arm.pose("home")
    assert math.isclose(r["goal"][6], 0.04, abs_tol=1e-6)          # 홈 가도 그리퍼는 그대로
    time.sleep(r["time"] + 0.05)
    with pytest.raises(ValueError):
        arm.pose("dance")
    st = arm.disconnect()
    assert not st["connected"] and "끊음" in st["msg"]
    assert any("슬립" in line for line in st["log"])


def _serve_arm(monkeypatch):
    monkeypatch.setattr(asv, "MIN_MOVE_S", 0.2)
    server = asv.make_server(fake_arms.FakeTA, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    monkeypatch.setattr(ra, "ARM_URL", "http://127.0.0.1:%d" % server.server_address[1])
    return server


def test_record_app_forwards_arm_commands(monkeypatch):
    server = _serve_arm(monkeypatch)
    try:
        assert ra.arm_status()["connected"] is False
        with pytest.raises(ValueError):
            ra.arm_command("connect", {"ip": "999.1.1.1"})
        with pytest.raises(ValueError):
            ra.arm_command("selfdestruct", {})
        ra.arm_command("connect", {"ip": "192.168.1.103"})
        r = ra.arm_command("jog", {"joint": 0, "deg": 5})
        assert math.isclose(r["goal"][0], math.radians(5))
        with pytest.raises(RuntimeError, match="움직이는 중"):
            ra.arm_command("jog", {"joint": 0, "deg": 5})
        assert ra.arm_status()["connected"] is True
    finally:
        server.shutdown()


def test_arm_server_off_message(monkeypatch):
    monkeypatch.setattr(ra, "ARM_URL", "http://127.0.0.1:9")   # 아무도 안 듣는 포트
    st = ra.arm_status()
    assert st["available"] is False and "꺼져" in st["error"]


def test_joint_logger_writes_during_recording(tmp_path, monkeypatch):
    server = _serve_arm(monkeypatch)
    try:
        monkeypatch.setattr(ra, "RECORD_DIR", str(tmp_path))
        sess = tmp_path / "20261117_120000"
        sess.mkdir()
        lg = ra.JointLogger()
        assert lg.step() is False                                   # 녹화 아님
        (tmp_path / "record_status.json").write_text(json.dumps(
            {"recording": True, "updated": time.time(), "session_dir": str(sess)}), encoding="utf-8")
        assert lg.step() is False                                   # 팔 연결 안 됨
        ra.arm_command("connect", {"ip": "192.168.1.103"})
        assert lg.step() and lg.step()
        rows = list(csv.reader(open(sess / "joints.csv", encoding="utf-8")))
        assert rows[0] == ra.JointLogger.HEADER and len(rows) == 3 and len(rows[1]) == len(rows[0])
        (tmp_path / "record_status.json").write_text(json.dumps(
            {"recording": False, "updated": time.time(), "session_dir": str(sess)}), encoding="utf-8")
        assert lg.step() is False                                   # 녹화 끝
    finally:
        server.shutdown()


def test_photo_poses(arm):
    arm.connect("192.168.1.103")
    for name, (label, q) in asv.PHOTO_POSES.items():
        assert len(q) == 6
        r = arm.pose(name)
        assert r["goal"][:6] == q and not r["cut"]
        time.sleep(r["time"] + 0.05)
    assert any("가까이 오른쪽" in line for line in arm.status()["log"])


def test_connect_unreachable_controller_fails_fast(monkeypatch):
    monkeypatch.setattr(asv, "controller_reachable", lambda ip, **kw: False)
    a = asv.Arm(fake_arms.FakeTA, check_tcp=True)
    t0 = time.monotonic()
    with pytest.raises(RuntimeError, match="닿지 않음"):
        a.connect("192.168.1.104")
    assert time.monotonic() - t0 < 1.0 and not a.connected()


def test_saved_poses_save_goto_clear(monkeypatch, tmp_path):
    monkeypatch.setattr(ra, "POSES_FILE", str(tmp_path / "saved_poses.json"))
    server = _serve_arm(monkeypatch)
    try:
        with pytest.raises(RuntimeError, match="연결 안 됨"):
            ra.arm_command("save", {"slot": "spacer/G1"})
        ra.arm_command("connect", {"ip": "192.168.1.104"})
        with pytest.raises(ValueError, match="비어"):
            ra.arm_command("goto", {"slot": "spacer/G1"})
        with pytest.raises(ValueError):
            ra.arm_command("save", {"slot": "spacer/G5"})
        r = ra.arm_command("jog", {"joint": 1, "deg": 10})
        time.sleep(r["time"] + 0.1)
        ra.arm_command("save", {"slot": "spacer/G1"})
        st = ra.arm_status()
        assert math.isclose(st["saved_poses"]["spacer/G1"]["joints"][1], math.radians(10), abs_tol=1e-4)
        r = ra.arm_command("jog", {"joint": 1, "deg": -10})
        time.sleep(r["time"] + 0.1)
        r = ra.arm_command("goto", {"slot": "spacer/G1"})
        assert math.isclose(r["goal"][1], math.radians(10), abs_tol=1e-4)
        time.sleep(r["time"] + 0.1)
        doc = json.load(open(ra.POSES_FILE, encoding="utf-8"))
        assert "spacer/G1" in doc["192.168.1.104"]   # 팔(IP)마다 따로 저장
        ra.arm_command("clear", {"slot": "spacer/G1"})
        assert "spacer/G1" not in ra.arm_status()["saved_poses"]
    finally:
        server.shutdown()


def test_anchor_pose_slots_2026_12_01():
    """앵커 8칸(G1A·G1A_END·G1B·G1B_END·G2~G5), 스페이서는 G1~G4 그대로. 옛 앵커 G1 은 칸 목록에서 빠짐."""
    assert [s for s, _ in ra.POSE_GROUP_SLOTS["anchor"]] == ["G1A", "G1A_END", "G1B", "G1B_END", "G2", "G3", "G4", "G5"]
    assert [s for s, _ in ra.POSE_GROUP_SLOTS["spacer"]] == ["G1", "G2", "G3", "G4"]
    assert "anchor/G1" not in ra.POSE_SLOTS and "anchor/G1B_END" in ra.POSE_SLOTS and "spacer/G1" in ra.POSE_SLOTS
    assert len(ra.POSE_SLOTS) == 12


def test_saved_poses_migrate_anchor_g1_to_g1a(monkeypatch, tmp_path):
    """저장 파일의 옛 anchor/G1 → anchor/G1A 로 한 번 옮겨 다시 씀. 새 칸에 값이 있으면 덮어쓰지 않음."""
    f = tmp_path / "saved_poses.json"
    monkeypatch.setattr(ra, "POSES_FILE", str(f))
    old = {"joints": [0.1] * 7, "saved": "2026-11-19 10:00:00"}
    keep = {"joints": [0.2] * 7, "saved": "2026-12-01 09:00:00"}
    f.write_text(json.dumps({"192.168.1.104": {"anchor/G1": old, "anchor/G2": old, "spacer/G1": old},
                             "rebot": {"anchor/G1": old, "anchor/G1A": keep}}), encoding="utf-8")
    p = ra.saved_poses({"ip": "192.168.1.104"})
    assert p["anchor/G1A"] == old and "anchor/G1" not in p and p["anchor/G2"] == old and p["spacer/G1"] == old
    doc = json.loads(f.read_text(encoding="utf-8"))
    assert "anchor/G1" not in doc["192.168.1.104"] and doc["192.168.1.104"]["anchor/G1A"] == old   # 파일에도 반영
    assert doc["rebot"]["anchor/G1A"] == keep and doc["rebot"]["anchor/G1"] == old   # 이미 있으면 그대로


def test_grip_profiles_bolt_and_anchor(tmp_path):
    """볼트용 = 0mm, 앵커용 = 따로 잰 닫힘. 연결하면 항상 볼트용으로 시작. 앵커용 닫힘은 한계를 먼저 낮춰 연결 오류 없음."""
    a = asv.Arm(fake_arms.FakeTA)
    a.calib_file = str(tmp_path / "grip_calib.json")
    a.connect("192.168.1.104")
    st = a.status()["grip"]
    assert st["profile"] == "bolt" and st["zeros"] == {"bolt": 0.0}
    with pytest.raises(RuntimeError, match="닫힘 위치가 아직 없음"):   # 앵커용 미보정 → 못 고름
        a.set_grip_profile("anchor")
    with pytest.raises(ValueError):
        a.set_grip_profile("xx")
    a.grip_open_close(False)                         # 볼트용 닫기 = 0mm 까지만 (앵커 손가락이면 덜 닫힘, 무리 없음)
    time.sleep(1.1)
    assert abs(a.positions()[6]) < 1e-6
    a._allow_grip_min(-0.0085)                       # 실제로는 컨트롤러 한계를 먼저 낮춘 뒤 손으로 끝까지 밂
    a.d.STOP_M = -0.00635                            # 가짜 팔: 앵커용 손가락 맞닿는 위치
    a.d.set_all_positions(a.positions()[:6] + [-0.00635], 0.0, False)
    st = a.grip_zero_here("anchor")["grip"]
    assert st["profile"] == "anchor" and abs(st["zeros"]["anchor"] + 0.00635) < 1e-6 and st["zeros"]["bolt"] == 0.0
    assert a.limits[6][0] <= -0.0083
    a.grip_open_close(True)
    time.sleep(1.1)
    assert abs(a.status()["grip"]["width_m"] - asv.GRIP_OPEN_M) < 1e-4    # 열기 = 앵커 닫힘 + 40mm
    a.d.STOP_M = 0.0065                              # 앵커(13mm) 잡음 → 손가락 한쪽 6.5mm 에서 멈춤
    a.grip_open_close(False)
    time.sleep(1.1)
    st = a.status()["grip"]
    assert st["state"] == "잡힘" and abs(st["width_m"] - 0.01285) < 1e-4
    a.set_grip_profile("bolt")
    assert a.status()["grip"]["zero_m"] == 0.0
    with pytest.raises(ValueError, match="이상"):     # 많이 벌어진 위치는 닫힘으로 저장 안 함
        a.grip_open_close(True)
        time.sleep(1.1)
        a.grip_zero_here("bolt")
    a.disconnect()
    b = asv.Arm(fake_arms.FakeTA)                          # 다시 연결: 저장값 유지, 볼트용으로 시작, 한계 미리 낮춤
    b.calib_file = a.calib_file
    b.connect("192.168.1.104")
    st = b.status()["grip"]
    assert st["profile"] == "bolt" and abs(st["zeros"]["anchor"] + 0.00635) < 1e-6
    assert b.limits[6][0] <= -0.0083
    b.set_grip_profile("anchor")
    assert abs(b.status()["grip"]["zero_m"] + 0.00635) < 1e-6


def test_linear_z_straight_down_and_up(arm):
    """앵커 끼우기: 손끝 수직 직선 ↓60mm / ↑60mm. 20mm/s, 한 번에 100mm 까지, 베이스보다 낮아도 됨, 이동 중 거부."""
    arm.connect("192.168.1.104")
    arm.d.set_all_positions([0.0, 1.0, 0.5, 0.0, 0.0, 0.0, 0.0], 0.0, False)
    z0 = arm.d.get_cartesian_positions()[2]
    r = arm.linear_z(-60)
    assert abs(r["goal"][2] - (z0 - 0.06)) < 1e-9 and r["goal"][:2] == r["from"][:2] and r["goal"][3:] == r["from"][3:]
    assert abs(r["time"] - 3.0) < 1e-9
    with pytest.raises(RuntimeError, match="움직이는 중"):
        arm.linear_z(60)
    time.sleep(3.1 + asv.LINEAR_FIX_SETTLE_S)          # 끝 맞춤 확인 시간까지 '움직이는 중'
    assert abs(arm.d.get_cartesian_positions()[2] - (z0 - 0.06)) < 1e-6
    arm.linear_z(60)
    time.sleep(3.1 + asv.LINEAR_FIX_SETTLE_S)
    assert abs(arm.d.get_cartesian_positions()[2] - z0) < 1e-6
    for bad in (0, 101, -150, "x", None):
        with pytest.raises(ValueError):
            arm.linear_z(bad)
    arm.d.set_all_positions([0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0], 0.0, False)   # 손끝이 베이스보다 낮아도
    assert arm.d.get_cartesian_positions()[2] < 0
    r = arm.linear_z(-60)                                                    # 더 내려감 (볼트가 낮은 자리)
    assert r["goal"][2] < r["from"][2] < 0


def test_linear_speed_for_scan(arm):
    """공중 이동(스캔)만 빠르게: speed_mm_s 는 20~100mm/s 로 묶임, 최소 1초."""
    arm.connect("192.168.1.104")
    arm.d.set_all_positions([0.0, 1.0, 0.5, 0.0, 0.0, 0.0, 0.0], 0.0, False)
    def want(t):
        return max(asv.MIN_MOVE_S, t)
    assert abs(arm.linear_move(0, 0, 90, speed_mm_s=80)["time"] - want(1.125)) < 1e-9
    arm.halt(); time.sleep(0.35)
    assert abs(arm.linear_move(0, 0, -90, speed_mm_s=5000)["time"] - want(0.9)) < 1e-9   # 100mm/s 로 묶임
    arm.halt(); time.sleep(0.35)
    assert abs(arm.linear_move(0, 0, 60, speed_mm_s=1)["time"] - want(3.0)) < 1e-9       # 20mm/s 아래로는 안 감
    arm.halt(); time.sleep(0.35)
    for bad in (0, -10, "x"):
        with pytest.raises(ValueError):
            arm.linear_move(0, 0, 10, speed_mm_s=bad)


def _scan_setup(tmp_path, monkeypatch):
    """가짜 팔 서버 + 가짜 카메라 녹화 + 작은 스캔(8곳)."""
    server = _serve_arm(monkeypatch)
    monkeypatch.setattr(asv, "LINEAR_SPEED_M_S", 1.0)
    monkeypatch.setenv("WXAI_RECORD_MOCK", "1")
    monkeypatch.setenv("WXAI_LIVE_DIR", str(tmp_path / "live"))
    monkeypatch.setattr(ra, "RECORD_DIR", str(tmp_path / "rec"))
    monkeypatch.setattr(ra, "POSES_FILE", str(tmp_path / "poses.json"))
    monkeypatch.setattr(ra, "_CONTROL", ra.JobManager(web_dir=str(tmp_path / "web")))
    monkeypatch.setattr(ra, "SCAN_XY_MM", (-30.0, 30.0))
    monkeypatch.setattr(ra, "SCAN_Z_MM", (50.0, 120.0))
    monkeypatch.setattr(ra, "SCAN_Z2_MM", (60.0, 110.0))
    monkeypatch.setattr(ra, "SCAN_SETTLE_S", 0.3)
    monkeypatch.setattr(ra, "SCAN_PRECHECK", False)        # 가짜 팔은 WXAI 기구학이 아님 (wxai_kin 은 따로 시험)
    ra.arm_command("connect", {"ip": "192.168.1.104"})
    ra.pose_command("save", {"slot": "spacer/G2"})
    return server


def _wait_scan(job, timeout=90):
    t_end = time.time() + timeout
    while job.running() and time.time() < t_end:
        time.sleep(0.2)
    assert not job.running()
    return job.status()


def test_scan_offsets_stay_above_saved_pose():
    pts = ra.scan_offsets()
    assert len(pts) == 50 and len(set(pts)) == 50
    assert min(p[2] for p in pts) >= 10 and max(p[2] for p in pts) <= 200
    assert max(abs(p[0]) for p in pts) <= 80 and max(abs(p[1]) for p in pts) <= 80
    # 시작(0,0,50) → 50곳 → 이웃 사이 축마다 100mm 이하 (arm_server 직선 이동 한계)
    path = [(0.0, 0.0, ra.SCAN_Z_MM[0])] + pts
    assert max(abs(a[k] - b[k]) for a, b in zip(path, path[1:]) for k in range(3)) <= 100
    assert ra.pick_frames([("s", 0, 100), ("s", 1, 200)], [150, 50, 2e9]) == [("s", 1, 200), ("s", 0, 100), None]


def test_scan_records_and_saves_photos(tmp_path, monkeypatch):
    server = _scan_setup(tmp_path, monkeypatch)
    try:
        job = ra.ScanJob()
        with pytest.raises(ValueError):
            job.start("spacer/G4")                       # 빈 칸
        job.start("spacer/G2")
        with pytest.raises(RuntimeError, match="이미"):
            job.start("spacer/G2")
        st = _wait_scan(job)
        assert st["photos"] == 8 and st["i"] == 8 and "스캔 끝" in st["msg"], st
        scan = os.path.join(st["dir"], "scan")
        rows = list(csv.DictReader(open(os.path.join(scan, "scan.csv"), encoding="utf-8")))
        assert len(rows) == 8 and all(os.path.exists(os.path.join(scan, r["file"])) for r in rows)
        assert min(float(r["dz_mm"]) for r in rows) >= 50
        assert not ra._CONTROL.running()                  # 녹화는 스캔이 끔
    finally:
        server.shutdown()


def test_full_size_scan_all_50(tmp_path, monkeypatch):
    """실제 크기 스캔 50곳이 다 찍힘. 2026-11-23 실기: 기준에서 +162mm 자리부터
    '한 번에 100mm' 검사에 걸려 16번째에서 멈췄음 (검사가 이번 이동이 아니라 기준 거리를 봤음)."""
    real = (ra.SCAN_XY_MM, ra.SCAN_Z_MM, ra.SCAN_Z2_MM)
    server = _scan_setup(tmp_path, monkeypatch)
    monkeypatch.setattr(ra, "SCAN_XY_MM", real[0])
    monkeypatch.setattr(ra, "SCAN_Z_MM", real[1])
    monkeypatch.setattr(ra, "SCAN_Z2_MM", real[2])
    monkeypatch.setattr(ra, "SCAN_SETTLE_S", 0.05)
    try:
        job = ra.ScanJob()
        job.start("spacer/G2")
        st = _wait_scan(job, timeout=240)
        assert st["photos"] == 50 and "스캔 끝" in st["msg"], st
    finally:
        server.shutdown()


def test_scan_stops_at_unreachable_point(tmp_path, monkeypatch):
    """팔이 못 가는 자리(x +30mm 쪽)를 드라이버가 거절하면 건너뛰지 않고 바로 멈춤.
    실기 2026-11-23: 거절 뒤 trossen 드라이버가 같은 IK 오류를 계속 내며 먹통 → 더 보내면 안 됨."""
    server = _scan_setup(tmp_path, monkeypatch)
    try:
        asv.ARM.d.UNREACH_X_M = asv.ARM.d.get_cartesian_positions()[0] + 0.01
        job = ra.ScanJob()
        job.start("spacer/G2")
        st = _wait_scan(job)
        assert st["photos"] == 1 and "못 감" in st["msg"] and "껐다 켜고" in st["msg"], st
    finally:
        asv.ARM.d.UNREACH_X_M = None
        server.shutdown()


def test_estop_cancels_scan_and_holds_arm(tmp_path, monkeypatch):
    server = _scan_setup(tmp_path, monkeypatch)
    try:
        job = ra.ScanJob()
        job.start("spacer/G2")
        t_end = time.time() + 60
        while job.status()["i"] < 2 and time.time() < t_end:
            time.sleep(0.1)
        r = job.estop()
        assert "비상 정지" in r["msg"]
        st = _wait_scan(job)
        assert "비상 정지로 스캔 취소" in st["msg"] and 2 <= st["photos"] < 8, st
        assert not ra._CONTROL.running()
        q1 = ra.arm_status()["joints"]
        time.sleep(1.0)
        assert ra.arm_status()["joints"] == q1            # 그 자리 고정 (더 안 움직임)
        assert ra.arm_status()["connected"] is True       # 힘 빼거나 끊지 않음
    finally:
        server.shutdown()


def test_scan_does_not_accumulate_sag(tmp_path, monkeypatch):
    """팔이 이동마다 2mm 처져도 스캔 끝 높이 오차는 2mm (기준 자세 고정). 예전 방식이면 8곳 × 2mm 쌓임."""
    server = _scan_setup(tmp_path, monkeypatch)
    try:
        asv.ARM.d.SAG_Z_M = 0.002
        job = ra.ScanJob()
        z_start = None
        job.start("spacer/G2")
        st = _wait_scan(job)
        assert st["photos"] == 8, st
        log = asv.ARM.log
        ref_lines = [l for l in log if "직선 ↑ 50mm" in l]
        assert ref_lines
        z_end = asv.ARM.d.get_cartesian_positions()[2]
        # 기준 = (G2 측정 높이 + 50mm) 명령값, 끝 = 기준 + 70mm - 처짐 2mm (한 번만)
        ra.arm_command("halt", {})
        q_g2 = ra.saved_poses(ra.arm_status())["spacer/G2"]["joints"]
        z_g2 = 0.25 + 0.1 * (q_g2[1] - q_g2[2])
        assert abs(z_end - (z_g2 + 0.120 - 0.002)) < 1e-4, (z_end, z_g2)
    finally:
        server.shutdown()


def test_probe_finds_floor_and_backs_off(arm, monkeypatch):
    """접촉 찾기: 가짜 바닥(지금보다 12mm 아래)에 닿으면 실제는 멈추고 명령만 내려감 → 멈춘 뒤 차이가 공중 기준보다
    2.5mm 넘게 커지는 걸음에서 멈추고 10mm 위로. 바닥 없으면 최대 거리에서 멈춤."""
    monkeypatch.setattr(asv, "PROBE_STEP_S", 0.01)
    monkeypatch.setattr(asv, "PROBE_SETTLE_S", 0.2)
    arm.connect("192.168.1.103")
    z0 = arm.d.get_cartesian_positions()[2]
    monkeypatch.setattr(fake_arms.FakeTA.TrossenArmDriver, "FLOOR_Z_M", z0 - 0.012)
    r = arm.probe(30, 1.0)
    assert r["contact"] and 15 <= r["down_mm"] <= 17 and r["contact_info"]["lag_mm"] - r["base_lag_mm"] > 2.5
    assert abs(r["contact_tip"][2] - (z0 - 0.012)) < 0.001
    assert abs(arm.d.get_cartesian_positions()[2] - (r["contact_tip"][2] + asv.PROBE_BACK_M)) < 0.001
    assert "ext_efforts" in arm.status() and len(arm.status()["ext_efforts"]) == 7
    monkeypatch.setattr(fake_arms.FakeTA.TrossenArmDriver, "FLOOR_Z_M", None)
    r = arm.probe(8, 1.0)
    assert not r["contact"] and r["down_mm"] == 8.0
    with pytest.raises(ValueError):
        arm.probe(80, 1.0)              # 50mm 넘게는 안 내려감
    with pytest.raises(ValueError):
        arm.probe(10, 5.0)              # 걸음은 2mm 까지


def test_probe_stops_on_halt(arm, monkeypatch):
    monkeypatch.setattr(asv, "PROBE_STEP_S", 0.02)
    monkeypatch.setattr(asv, "PROBE_SETTLE_S", 0.2)
    arm.connect("192.168.1.103")
    t = threading.Timer(0.5, arm.halt)
    t.start()
    with pytest.raises(RuntimeError, match="비상 정지"):
        arm.probe(40, 1.0)
    t.join()


def test_probe_ignores_stiction_at_start(arm, monkeypatch):
    """3차 실기: 처음 몇 걸음 팔이 안 움직이다(정지 마찰) 따라가면 차이가 커지는데, 그건 접촉이 아님 → 바닥까지 가서 감지."""
    monkeypatch.setattr(asv, "PROBE_STEP_S", 0.01)
    monkeypatch.setattr(asv, "PROBE_SETTLE_S", 0.2)
    arm.connect("192.168.1.103")
    z0 = arm.d.get_cartesian_positions()[2]
    monkeypatch.setattr(fake_arms.FakeTA.TrossenArmDriver, "FLOOR_Z_M", z0 - 0.015)
    real = fake_arms.FakeTA.TrossenArmDriver.set_cartesian_positions
    n = {"k": 0}

    def sticky(self, goal, *a, **kw):
        n["k"] += 1
        if n["k"] <= 4:                 # 처음 4걸음은 안 움직임
            return None
        return real(self, goal, *a, **kw)

    monkeypatch.setattr(fake_arms.FakeTA.TrossenArmDriver, "set_cartesian_positions", sticky)
    r = arm.probe(30, 1.0)
    assert r["contact"] and abs(r["contact_tip"][2] - (z0 - 0.015)) < 0.001


def test_joint_record_without_camera(arm, tmp_path):
    """관절 녹화: 카메라 없이 joints.csv(드라이버 값) + commands.csv(명령), 끊기면 자동 정지."""
    import csv
    import json as _json

    arm.jrec.base_dir = str(tmp_path)
    with pytest.raises(RuntimeError, match="연결 먼저"):
        arm.joint_record(True)
    arm.connect("192.168.1.103")
    with pytest.raises(ValueError):
        arm.joint_record(True, hz=500)
    st = arm.joint_record(True, hz=100, note="시험")
    assert st["on"] and arm.status()["jrec"]["on"]
    with pytest.raises(RuntimeError, match="이미"):
        arm.joint_record(True)
    arm.linear_move(0, 0, -10)
    time.sleep(0.3)
    st = arm.joint_record(False)
    assert not st["on"] and st["rows"] >= 10
    d = os.path.dirname(st["path"])
    rows = list(csv.reader(open(st["path"], encoding="utf-8")))
    assert rows[0] == asv.JREC_HEADER and len(rows[1]) == len(asv.JREC_HEADER)
    assert rows[1][4] != "" and rows[1][-6] != ""          # 관절·손끝 좌표가 들어감
    cmds = list(csv.DictReader(open(os.path.join(d, "commands.csv"), encoding="utf-8")))
    assert [c["kind"] for c in cmds] == ["linear"]
    assert len(_json.loads(cmds[0]["goal"])) == 6
    assert _json.load(open(os.path.join(d, "info.json"), encoding="utf-8"))["note"] == "시험"
    arm.joint_record(True)
    time.sleep(0.1)
    arm.disconnect()
    assert not arm.jrec.on and arm.jrec.rows > 0


def _wait_idle(arm, limit=10.0):
    t_end = time.monotonic() + limit
    time.sleep(0.05)
    while arm.busy() and time.monotonic() < t_end:
        time.sleep(0.05)
    time.sleep(0.1)


def test_linear_chain_from_last_goal(arm, monkeypatch):
    """A. 이어 누르기: 처져서 목표에 못 가도 다음 직선은 바로 전 '목표'에서 출발 → 왕복해도 안 쌓임."""
    arm.connect("192.168.1.104")
    arm.d.set_all_positions([0.0, 1.0, 0.5, 0.0, 0.0, 0.0, 0.0], 0.0, False)
    arm.d.SAG_Z_M = 0.004                       # 매번 명령보다 4mm 처짐
    z0 = arm.d.get_cartesian_positions()[2]
    r1 = arm.linear_move(0, 0, -10, fix=False)
    assert not r1["chained"]
    _wait_idle(arm)
    r2 = arm.linear_move(0, 0, 10, fix=False)
    assert r2["chained"] and abs(r2["goal"][2] - z0) < 1e-9          # 실측(z0-14mm)이 아니라 목표(z0-10mm)에서
    _wait_idle(arm)
    arm.jog(0, 1)                                                     # 다른 명령 → 이어 누르기 끊김
    _wait_idle(arm)
    assert not arm.linear_move(0, 0, -10, fix=False)["chained"]


def test_linear_fix_end_error(arm, monkeypatch):
    """B. 끝 맞추기: 처진 만큼 더 명령해 1mm 안으로. 막혀서 안 줄면 그만, 더하는 양은 최대 12mm."""
    monkeypatch.setattr(asv, "LINEAR_FIX_SETTLE_S", 0.1)
    monkeypatch.setattr(asv, "LINEAR_FIX_MOVE_S", 0.1)
    arm.connect("192.168.1.104")
    arm.d.set_all_positions([0.0, 1.0, 0.5, 0.0, 0.0, 0.0, 0.0], 0.0, False)
    arm.d.SAG_Z_M = 0.004
    r = arm.linear_move(0, 0, -10)
    assert r["fix"]
    _wait_idle(arm)
    assert abs(arm.d.get_cartesian_positions()[2] - r["goal"][2]) <= asv.LINEAR_FIX_TOL_M
    assert "끝 맞춤" in arm.msg
    # 바닥에 막힘: 목표까지 못 내려감 → 한 번 더 밀어 보고 안 줄면 그만
    arm.d.SAG_Z_M = 0.0
    z = arm.d.get_cartesian_positions()[2]
    arm.d.FLOOR_Z_M = z - 0.005
    r = arm.linear_move(0, 0, -10)
    _wait_idle(arm)
    assert "안 줄어" in arm.msg
    assert abs(arm.d.get_cartesian_positions()[2] - (z - 0.005)) < 1e-6
    arm.d.FLOOR_Z_M = None
    # 스캔(ref 있음)은 끝 맞춤 안 함
    cur = arm.d.get_cartesian_positions()
    assert not arm.linear_move(0, 0, 10, ref=cur)["fix"]


def test_linear_fix_cancelled_by_halt(arm, monkeypatch):
    """끝 맞추기 중 멈춤 → 보정 안 함."""
    monkeypatch.setattr(asv, "LINEAR_FIX_SETTLE_S", 0.3)
    arm.connect("192.168.1.104")
    arm.d.set_all_positions([0.0, 1.0, 0.5, 0.0, 0.0, 0.0, 0.0], 0.0, False)
    arm.d.SAG_Z_M = 0.004
    r = arm.linear_move(0, 0, -10)
    time.sleep(r["time"] + 0.05)
    arm.halt()
    time.sleep(0.8)
    assert abs(arm.d.get_cartesian_positions()[2] - (r["goal"][2] - 0.004)) < 1e-6


def test_driver_config_read_only(arm):
    """드라이버 설정 읽기: 연결 전엔 거절, 연결 뒤엔 있는 getter 만 읽고 팔은 안 움직임."""
    with pytest.raises(RuntimeError, match="연결 먼저"):
        arm.driver_config()
    arm.connect("192.168.1.103")
    q0 = arm.d.get_all_positions()
    cfg = arm.driver_config()
    assert len(cfg["all_positions"]) == 7 and len(cfg["cartesian_positions"]) == 6
    assert "yaml" not in cfg                      # 가짜 드라이버엔 save_configs_to_file 없음
    assert arm.d.get_all_positions() == q0
