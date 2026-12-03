# D405 컬러 1장 + 컬러에 맞춘 깊이(여러 장 중앙값) → npz.
# 실행: cam_python.sh rs_grab.py OUT.npz [N]   (pyrealsense2 는 시스템 python 에만 있음)
# 녹화·화면 확인이 카메라를 쓰고 있으면 실패한다 → 그때는 녹화를 먼저 정지.
import sys, json
import numpy as np
import pyrealsense2 as rs

out = sys.argv[1]
n = int(sys.argv[2]) if len(sys.argv) > 2 else 9
W, H = 848, 480
pipe, cfg = rs.pipeline(), rs.config()
cfg.enable_stream(rs.stream.color, W, H, rs.format.bgr8, 15)
cfg.enable_stream(rs.stream.depth, W, H, rs.format.z16, 15)
prof = pipe.start(cfg)
try:
    scale = prof.get_device().first_depth_sensor().get_depth_scale()
    i = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    intr = {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy, "ppx": i.ppx, "ppy": i.ppy,
            "model": str(i.model), "coeffs": list(i.coeffs)}
    align = rs.align(rs.stream.color)
    # 자동노출 안정: 최소 30장 버리고, 밝기(평균)가 40~170 안에 5장 연속 들어올 때까지 (최대 60장)
    # (켠 직후 찍으면 하얗게 날아감 — 140126)
    good, bright = 0, None
    for i in range(60):
        f0 = pipe.wait_for_frames(5000).get_color_frame()
        if not f0:
            continue
        bright = float(np.asanyarray(f0.get_data())[::8, ::8].mean())
        good = good + 1 if 40 <= bright <= 170 else 0
        if i >= 30 and good >= 5:
            break
    # 자동노출이 엉뚱하게(예: 65ms 최대로) 잡혀 하얗게/까맣게 나오면 → 수동 노출로 밝기 80~150 맞춤 (140203)
    sensor = prof.get_device().first_depth_sensor()          # D405: 컬러도 같은 스테레오 모듈
    manual = None
    if bright is None or not 40 <= bright <= 170:
        exp = 8000.0
        sensor.set_option(rs.option.enable_auto_exposure, 0)
        for _ in range(10):
            sensor.set_option(rs.option.exposure, exp)
            for _ in range(6):
                f0 = pipe.wait_for_frames(5000).get_color_frame()
            bright = float(np.asanyarray(f0.get_data())[::8, ::8].mean())
            if 80 <= bright <= 150:
                break
            exp = float(np.clip(exp * (115.0 / max(bright, 5.0)) ** 1.0, 100, 60000))
        manual = exp
    deps, color = [], None
    for _ in range(n):
        f = align.process(pipe.wait_for_frames(5000))
        c, d = f.get_color_frame(), f.get_depth_frame()
        if not c or not d:
            continue
        color = np.asanyarray(c.get_data()).copy()
        deps.append(np.asanyarray(d.get_data()).astype(np.float32))
    st = np.stack(deps)
    st[st == 0] = np.nan
    depth = np.nanmedian(st, axis=0) * scale                 # m, 없는 곳 nan
    np.savez_compressed(out, color=color, depth=depth.astype(np.float32), intr=json.dumps(intr))
    print(json.dumps({"ok": True, "frames": len(deps), "valid": float(np.isfinite(depth).mean()),
                      "bright": bright, "warmup": i + 1, "manual_exposure_us": manual, "intr": intr}))
finally:
    try:
        prof.get_device().first_depth_sensor().set_option(rs.option.enable_auto_exposure, 1)   # 다른 프로그램을 위해 되돌림
    except Exception:
        pass
    pipe.stop()
