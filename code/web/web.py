#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""web.py —— 树莓派小车网页遥控

    手机/电脑浏览器  ->  http://树莓派IP:8000  ->  本进程
                     ->  TCP 127.0.0.1:8888    ->  car_server1  ->  电机 + 云台

用法:
    python3 web.py                # car_server1 在 8888，网页开在 8000
    python3 web.py 8888 8000      # 自定义 car_server 端口 和 网页端口

前提: 先把 ./car_server1 8888 跑起来，本程序只是它的"翻译层"。

和 car_server1 之间保持一条长连接，所以不会触发
"断开连接就停车" 和 "两条指令粘连" 这两个坑。
"""
import json
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CAR_HOST = "127.0.0.1"
CAR_PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8888
WEB_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 7000

# 云台行程，和 car_server1.c 里的宏保持一致
PAN_MIN, PAN_MAX = 0, 180      # 通道 13：0 最右, 90 正前, 180 最左
TILT_MIN, TILT_MAX = 0, 90     # 通道 14：0 最上, 90 最下
STEP = 10

state = {"pan": 90, "tilt": 45}
car = None
car_lock = threading.Lock()

MOVE_CODES = ("A", "B", "C", "D", "E")
GIMBAL_CODES = ("L", "I", "K", "J")


def car_send(payload: bytes) -> bool:
    """往 car_server1 发一条指令，断了就重连一次"""
    global car
    with car_lock:
        if car is None:
            try:
                car = socket.create_connection((CAR_HOST, CAR_PORT), timeout=2)
                car.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print("[web] 已连接 car_server %s:%d" % (CAR_HOST, CAR_PORT))
            except OSError as exc:
                car = None
                print("[web] 连不上 car_server: %s" % exc)
                return False
        try:
            car.sendall(payload)
            return True
        except OSError:
            try:
                car.close()
            except OSError:
                pass
            car = None
            return False


def apply_code(code: str) -> bool:
    """先更新本地角度，再发给小车；返回是否真的发出去了"""
    code = code.upper()

    if code in MOVE_CODES:
        print("[web] 行驶 %s" % code)
        return car_send(("ON" + code).encode("ascii"))

    if code == "L":
        state["pan"] = min(PAN_MAX, state["pan"] + STEP)
    elif code == "I":
        state["pan"] = max(PAN_MIN, state["pan"] - STEP)
    elif code == "K":
        state["tilt"] = max(TILT_MIN, state["tilt"] - STEP)
    elif code == "J":
        state["tilt"] = min(TILT_MAX, state["tilt"] + STEP)
    else:
        return False

    print("[web] 云台 %s -> pan=%d tilt=%d" % (code, state["pan"], state["tilt"]))
    return car_send(("ON" + code).encode("ascii"))


def reset_gimbal():
    """按当前角度算出要走几步，一步一步回中"""
    guard = 0
    while state["pan"] != 90 and guard < 40:
        apply_code("I" if state["pan"] > 90 else "L")
        time.sleep(0.09)
        guard += 1
    while state["tilt"] != 45 and guard < 40:
        apply_code("K" if state["tilt"] > 45 else "J")
        time.sleep(0.09)
        guard += 1


PAGE = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>树莓派小车遥控</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;padding:16px;min-height:100vh;background:#0f1115;color:#e8eaed;
     font-family:-apple-system,"PingFang SC","Microsoft YaHei",sans-serif;
     display:flex;flex-direction:column;align-items:center;gap:14px;
     user-select:none;-webkit-user-select:none;overflow:hidden}
h1{margin:4px 0 0;font-size:18px;font-weight:600;letter-spacing:.02em}
.bar{display:flex;gap:8px;align-items:center;font-size:13px;color:#9aa0a6;min-height:18px}
.dot{width:8px;height:8px;border-radius:50%;background:#5f6368;flex:none}
.dot.on{background:#34d399}
.pad{display:grid;grid-template-columns:repeat(3,84px);grid-template-rows:repeat(3,84px);gap:10px}
button{font:inherit;border:0;border-radius:16px;background:#23262d;color:#e8eaed;
       font-size:16px;font-weight:600;display:flex;align-items:center;justify-content:center;
       touch-action:none;transition:background .08s,transform .08s}
button:active{background:#3b82f6;transform:scale(.96)}
.stop{background:#3a1f24;color:#fca5a5}
.stop:active{background:#ef4444;color:#fff}
.lbl{font-size:12px;color:#9aa0a6;letter-spacing:.08em;margin-top:2px}
.gimbal{display:grid;grid-template-columns:repeat(3,72px);grid-template-rows:repeat(3,54px);gap:8px}
.gimbal button{font-size:14px;border-radius:14px;background:#1b1e24}
.gimbal button:active{background:#3b82f6}
.gimbal .reset{background:#1b1e24;color:#93c5fd;font-size:13px}
.tip{font-size:12px;color:#5f6368;text-align:center;line-height:1.7;max-width:300px}
</style>
</head>
<body>
<h1>树莓派小车遥控</h1>
<div class="bar"><span id="dot" class="dot"></span><span id="st">正在连接…</span></div>

<div class="pad">
  <span></span><button data-dir="A">前进</button><span></span>
  <button data-dir="C">左转</button><button class="stop" data-stop="1">停</button><button data-dir="D">右转</button>
  <span></span><button data-dir="B">后退</button><span></span>
</div>

<div class="lbl">云 台</div>
<div class="gimbal">
  <span></span><button data-dir="K">上</button><span></span>
  <button data-dir="L">左</button><button class="reset" data-reset="1">回中</button><button data-dir="I">右</button>
  <span></span><button data-dir="J">下</button><span></span>
</div>

<p class="tip">按住方向键行走，松手自动停车<br>云台每点一次转 10°</p>

<script>
var dot = document.getElementById('dot');
var st  = document.getElementById('st');

function paint(ok, j) {
  if (ok) {
    dot.classList.add('on');
    st.textContent = '已连接 · 水平 ' + j.pan + '° · 俯仰 ' + j.tilt + '°';
  } else {
    dot.classList.remove('on');
    st.textContent = '连接失败，检查树莓派上的 car_server1';
  }
}

function send(code) {
  fetch('/cmd', {method: 'POST', body: code, cache: 'no-store'})
    .then(function (r) { if (!r.ok) throw new Error(r.status); return r.json(); })
    .then(function (j) { paint(true, j); })
    .catch(function () { paint(false); });
}

function reset() {
  fetch('/reset', {method: 'POST', cache: 'no-store'})
    .then(function (r) { return r.json(); })
    .then(function (j) { paint(true, j); })
    .catch(function () { paint(false); });
}

document.querySelectorAll('[data-dir]').forEach(function (b) {
  var dir = b.dataset.dir;
  var moving = (dir === 'A' || dir === 'B' || dir === 'C' || dir === 'D');

  b.addEventListener('pointerdown', function (e) {
    e.preventDefault();
    if (b.setPointerCapture) { try { b.setPointerCapture(e.pointerId); } catch (x) {} }
    send(dir);
  });

  function stopIt(e) {
    if (!moving) return;
    e.preventDefault();
    send('E');
  }
  b.addEventListener('pointerup', stopIt);
  b.addEventListener('pointercancel', stopIt);
});

document.querySelector('[data-stop]').addEventListener('pointerdown', function (e) {
  e.preventDefault();
  send('E');
});

document.querySelector('[data-reset]').addEventListener('pointerdown', function (e) {
  e.preventDefault();
  reset();
});

// 键盘：WASD 行驶，方向键转云台
var keymap = {w:'A', s:'B', a:'C', d:'D', ArrowLeft:'L', ArrowRight:'I',
              ArrowUp:'K', ArrowDown:'J', ' ':'E'};
var held = {};

window.addEventListener('keydown', function (e) {
  var c = keymap[e.key];
  if (!c) return;
  e.preventDefault();
  if (held[e.key]) return;
  held[e.key] = 1;
  send(c);
});

window.addEventListener('keyup', function (e) {
  if (!keymap[e.key]) return;
  held[e.key] = 0;
  if ('ABCD'.indexOf(keymap[e.key]) >= 0) send('E');
});
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def _send_json(self, obj, status=200):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/state":
            self._send_json(state)
        else:
            self.send_response(204)
            self.end_headers()

    def do_POST(self):
        if self.path == "/cmd":
            n = int(self.headers.get("Content-Length") or 0)
            code = self.rfile.read(n).decode("ascii", "ignore").strip().upper()[:1]
            if not code:
                self._send_json({"ok": False, "err": "empty"}, 400)
                return
            ok = apply_code(code)
            self._send_json({"ok": ok, "pan": state["pan"], "tilt": state["tilt"]})
        elif self.path == "/reset":
            reset_gimbal()
            self._send_json({"ok": True, "pan": state["pan"], "tilt": state["tilt"]})
        else:
            self.send_response(204)
            self.end_headers()

    def log_message(self, fmt, *args):
        pass


def main():
    print("[web] 网页地址: http://<树莓派IP>:%d" % WEB_PORT)
    print("[web] 转发目标: %s:%d" % (CAR_HOST, CAR_PORT))
    srv = ThreadingHTTPServer(("0.0.0.0", WEB_PORT), Handler)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n[web] 退出")
        srv.server_close()


if __name__ == "__main__":
    main()
