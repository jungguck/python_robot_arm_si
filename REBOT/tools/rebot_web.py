# reBot B601-RS 관절별 조그 웹 (TX-EDGE-010, ~/rebot_ws)
# 실행: ~/rebot_ws/.venv/bin/python ~/rebot_ws/rebot_web.py   (127.0.0.1:18120)
# 노트북: ssh -N -L 18120:127.0.0.1:18120 tx-edge-010  ->  http://127.0.0.1:18120
#
# 안전 규칙
#  - CAN 은 이 프로세스의 제어 스레드 하나만 만진다.
#  - 관절은 '켜기' 한 관절만 움직인다. 켤 때 현재 위치가 목표가 된다(튀지 않음).
#  - 한 번에 움직이는 양은 MAX_STEP_DEG 이하, 켤 때 위치 기준 ±SOFT_RANGE_DEG 밖으로는 못 간다.
#  - 브라우저 하트비트가 HEARTBEAT_S 동안 없으면 모든 목표를 현재 위치로 고정(정지·유지).
#  - '정지' = 현재 위치 유지(토크 유지). '전체 끄기' = 토크 해제(중력 관절은 처짐!).
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from motorbridge import Controller, Mode

CHANNEL = "can0"
JOINTS = list(range(1, 8))
FEEDBACK_ID = 0xFD
# 공식 reBotArm_control_py config/rebotarm_rs.yaml 값
MODELS = {1: "rs-06", 2: "rs-06", 3: "rs-06", 4: "rs-00", 5: "rs-00", 6: "rs-00", 7: "rs-00"}
PV_GAINS = {  # joint: (pos_kp, vel_kp, vel_ki)
    1: (13.0, 12.0, 0.1), 2: (16.0, 14.0, 0.1), 3: (14.0, 14.0, 0.1),
    4: (20.0, 5.0, 0.1), 5: (10.0, 4.0, 0.1), 6: (10.0, 4.0, 0.1), 7: (10.0, 4.0, 0.1),
}
PARAM_MECH_POS = 0x7019
CTRL_HZ = 25
READ_EVERY = 3            # 제어 3틱마다 위치 읽기
MAX_STEP_DEG = 15.0
SOFT_RANGE_DEG = 60.0
VLIM_DEFAULT = 0.3        # rad/s
VLIM_MAX = 0.8
HEARTBEAT_S = 2.0
BIND = ("127.0.0.1", 18120)

lock = threading.Lock()
state = {
    j: {"pos": None, "target": None, "enabled": False, "anchor": None, "err": ""}
    for j in JOINTS
}
cfg = {"vlim": VLIM_DEFAULT}
queue = []                # [(op, joint)]  op: enable | disable
last_beat = [time.time()]
info = {"bus": "starting", "loop_hz": 0.0, "hold_by_watchdog": False}


def control_loop():
    try:
        ctrl = Controller(CHANNEL)
        motors = {j: ctrl.add_robstride_motor(j, FEEDBACK_ID, MODELS[j]) for j in JOINTS}
    except Exception as e:  # noqa: BLE001
        info["bus"] = f"ERROR: {e}"
        return
    info["bus"] = "ok"
    tick = 0
    t_last = time.time()
    while True:
        t0 = time.time()
        info["loop_hz"] = round(1.0 / max(t0 - t_last, 1e-6), 1)
        t_last = t0
        # 1) 켜기/끄기 요청 처리
        with lock:
            todo, queue[:] = list(queue), []
        for op, j in todo:
            m = motors[j]
            try:
                if op == "enable":
                    p = m.robstride_get_param_f32(PARAM_MECH_POS, timeout_ms=300)
                    m.clear_error()
                    pos_kp, vel_kp, vel_ki = PV_GAINS[j]
                    for pid, val in ((0x7017, cfg["vlim"]), (0x701F, vel_kp), (0x7020, vel_ki), (0x701E, pos_kp)):
                        m.robstride_write_param_f32(pid, val)
                        time.sleep(0.01)
                    m.ensure_mode(Mode.POS_VEL, 1000)
                    m.enable()
                    time.sleep(0.05)
                    m.send_pos_vel(p, cfg["vlim"])
                    with lock:
                        s = state[j]
                        s.update(pos=p, target=p, anchor=p, enabled=True, err="")
                elif op == "disable":
                    m.disable()
                    with lock:
                        state[j].update(enabled=False, target=None, anchor=None)
            except Exception as e:  # noqa: BLE001
                with lock:
                    state[j]["err"] = f"{op}: {e}"
                    if op == "enable":
                        state[j]["enabled"] = False
                try:
                    if op == "enable":
                        m.disable()
                except Exception:  # noqa: BLE001
                    pass

        # 2) 워치독: 브라우저가 끊기면 현재 위치로 고정
        with lock:
            stale = time.time() - last_beat[0] > HEARTBEAT_S
            if stale and not info["hold_by_watchdog"]:
                for s in state.values():
                    if s["enabled"] and s["pos"] is not None:
                        s["target"] = s["pos"]
            info["hold_by_watchdog"] = stale
            cmds = [(j, s["target"]) for j, s in state.items() if s["enabled"] and s["target"] is not None]
            vlim = cfg["vlim"]

        # 3) 켜진 관절에 위치 명령
        for j, tgt in cmds:
            try:
                motors[j].send_pos_vel(tgt, vlim)
            except Exception as e:  # noqa: BLE001
                with lock:
                    state[j]["err"] = f"send: {e}"

        # 4) 위치 읽기
        if tick % READ_EVERY == 0:
            for j in JOINTS:
                try:
                    p = motors[j].robstride_get_param_f32(PARAM_MECH_POS, timeout_ms=100)
                    with lock:
                        state[j]["pos"] = p
                        if state[j]["err"].startswith("read"):
                            state[j]["err"] = ""
                except Exception as e:  # noqa: BLE001
                    with lock:
                        state[j]["err"] = f"read: {e}"
        tick += 1
        now = time.time()
        time.sleep(max(0.0, 1.0 / CTRL_HZ - (now - t0)))


def snapshot():
    with lock:
        joints = []
        for j, s in state.items():
            d = lambda v: None if v is None else round(math.degrees(v), 2)  # noqa: E731
            lo = hi = None
            if s["anchor"] is not None:
                lo, hi = d(s["anchor"]) - SOFT_RANGE_DEG, d(s["anchor"]) + SOFT_RANGE_DEG
            joints.append({"id": j, "pos": d(s["pos"]), "target": d(s["target"]),
                           "enabled": s["enabled"], "lo": lo, "hi": hi, "err": s["err"]})
        return {"joints": joints, "vlim": cfg["vlim"], "vlim_max": VLIM_MAX,
                "max_step": MAX_STEP_DEG, **info}


def handle(cmd: dict):
    op = cmd.get("op")
    with lock:
        last_beat[0] = time.time()
        if op == "beat":
            return
        if op == "vlim":
            cfg["vlim"] = min(max(float(cmd["value"]), 0.05), VLIM_MAX)
            return
        if op == "stop":                       # 전체 현재 위치 유지
            for s in state.values():
                if s["enabled"] and s["pos"] is not None:
                    s["target"] = s["pos"]
            return
        if op == "disable_all":
            for j, s in state.items():
                if s["enabled"]:
                    queue.append(("disable", j))
            return
        j = int(cmd.get("joint", 0))
        if j not in state:
            raise ValueError("joint 1~7")
        s = state[j]
        if op in ("enable", "disable"):
            queue.append((op, j))
            return
        if op == "step":
            if not s["enabled"]:
                raise ValueError(f"J{j} 가 꺼져 있음")
            step = float(cmd["deg"])
            if abs(step) > MAX_STEP_DEG:
                raise ValueError(f"한 번에 {MAX_STEP_DEG}도 이하")
            base = s["target"] if s["target"] is not None else s["pos"]
            new = base + math.radians(step)
            lo = s["anchor"] - math.radians(SOFT_RANGE_DEG)
            hi = s["anchor"] + math.radians(SOFT_RANGE_DEG)
            s["target"] = min(max(new, lo), hi)
            return
    raise ValueError(f"unknown op {op}")


PAGE = r"""<!doctype html><html lang="ko"><meta charset="utf-8">
<title>reBot RS 관절 조그 (TX-EDGE-010)</title>
<style>
body{font-family:system-ui,sans-serif;margin:16px;background:#f6f7f9;color:#1d232b}
h1{font-size:18px;margin:0 0 4px} .sub{color:#5b6573;font-size:13px;margin-bottom:12px}
table{border-collapse:collapse;background:#fff;box-shadow:0 1px 3px #0002}
th,td{padding:6px 10px;border-bottom:1px solid #e3e6ea;text-align:center;font-size:14px}
th{background:#eef1f4} td.num{font-variant-numeric:tabular-nums;min-width:70px}
button{font-size:14px;padding:5px 9px;margin:1px;border:1px solid #b9c0c9;border-radius:5px;background:#fff;cursor:pointer}
button:disabled{opacity:.35;cursor:default}
.on{background:#1f7a4d;color:#fff;border-color:#1f7a4d} .err{color:#b42318;font-size:12px;text-align:left;max-width:260px}
.bar{margin:12px 0;display:flex;gap:10px;align-items:center;flex-wrap:wrap}
.stop{background:#d97706;color:#fff;border-color:#d97706;font-weight:600;padding:8px 16px}
.off{background:#b42318;color:#fff;border-color:#b42318;padding:8px 16px}
.warn{background:#fff4e5;border:1px solid #f0b46a;padding:6px 10px;border-radius:5px;font-size:13px}
</style>
<h1>reBot B601-RS 관절 조그 — TX-EDGE-010</h1>
<div class="sub">켜기 → ±버튼. 켤 때 위치 기준 ±60° 안에서만, 한 번에 15° 이하. 페이지를 닫거나 끊기면 2초 뒤 제자리 유지.</div>
<div class="bar">
 <button class="stop" onclick="send({op:'stop'})">■ 정지 (제자리 유지)</button>
 <button class="off" onclick="if(confirm('전체 토크를 끕니다. J2·J3 등은 중력으로 떨어질 수 있어요. 손으로 받치셨나요?'))send({op:'disable_all'})">전체 끄기</button>
 속도 <input id="v" type="range" min="0.05" step="0.05" oninput="vl.textContent=this.value" onchange="send({op:'vlim',value:+this.value})">
 <span id="vl"></span> rad/s
 <span id="st" class="warn"></span>
</div>
<table><thead><tr><th>관절</th><th>토크</th><th>현재(°)</th><th>목표(°)</th><th>이동</th><th>허용범위</th><th></th></tr></thead>
<tbody id="tb"></tbody></table>
<script>
const steps=[-10,-5,-1,1,5,10];
async function send(c){const r=await fetch('/api/cmd',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(c)});
 if(!r.ok){alert(await r.text())}}
function row(j){
 const b=steps.map(s=>`<button ${j.enabled?'':'disabled'} onclick="send({op:'step',joint:${j.id},deg:${s}})">${s>0?'+':''}${s}</button>`).join('');
 const t=j.enabled?`<button class="on" onclick="send({op:'disable',joint:${j.id}})">켜짐</button>`
   :`<button onclick="if(${j.id}==2||${j.id}==3?confirm('J${j.id}: 켜는 순간은 괜찮지만, 끌 때 팔이 처질 수 있어요. 계속할까요?'):true)send({op:'enable',joint:${j.id}})">꺼짐</button>`;
 return `<tr><td><b>J${j.id}</b>${j.id==7?' (그리퍼)':''}</td><td>${t}</td><td class="num">${j.pos??'-'}</td><td class="num">${j.target??'-'}</td>
 <td>${b}</td><td class="num">${j.lo==null?'-':j.lo.toFixed(0)+' ~ '+j.hi.toFixed(0)}</td><td class="err">${j.err||''}</td></tr>`}
let first=true;
async function poll(){try{const r=await fetch('/api/state');const s=await r.json();
 tb.innerHTML=s.joints.map(row).join('');
 if(first){v.max=s.vlim_max;v.value=s.vlim;vl.textContent=s.vlim;first=false}
 st.textContent=`CAN ${s.bus} · 제어 ${s.loop_hz}Hz`+(s.hold_by_watchdog?' · 하트비트 끊김 → 제자리 유지 중':'');
}catch(e){st.textContent='서버 연결 끊김'}}
setInterval(poll,300);setInterval(()=>send({op:'beat'}),500);poll();
</script></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _out(self, code, body, ctype="application/json; charset=utf-8"):
        b = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        if self.path == "/":
            self._out(200, PAGE, "text/html; charset=utf-8")
        elif self.path == "/api/state":
            self._out(200, json.dumps(snapshot(), ensure_ascii=False))
        else:
            self._out(404, "not found")

    def do_POST(self):
        if self.path != "/api/cmd":
            return self._out(404, "not found")
        try:
            n = int(self.headers.get("Content-Length", 0))
            handle(json.loads(self.rfile.read(n) or b"{}"))
            self._out(200, '{"ok":true}')
        except Exception as e:  # noqa: BLE001
            self._out(400, str(e), "text/plain; charset=utf-8")


if __name__ == "__main__":
    threading.Thread(target=control_loop, daemon=True).start()
    print(f"reBot web on http://{BIND[0]}:{BIND[1]}", flush=True)
    ThreadingHTTPServer(BIND, H).serve_forever()
