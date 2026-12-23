#!/usr/bin/env python3
"""BAEKGU phone teleop server: standard library only, no hardware access.

Serves a one-page phone controller on the local network and keeps the latest command.
  GET  /?k=<token>      controller page (joystick, turn slider, STOP)
  POST /cmd?k=<token>   {"vx","vy","wz","stop","seq"} sent by the page every 50 ms while open
                        (seq = sender clock in ms, so older packets are dropped)
  GET  /state?k=<token> robot state for the page (supervisor state, reason, command in use)
The walking loop reads CommandSource.latest() -> (cmd, received_time, stop) and passes it to
supervisor.Supervisor.step(), which clamps, rate limits, stands on a stale link and latches STOP.
A random token in the URL keeps other devices on the network out (not encryption: LAN only).

  python3 phone_server.py --port 8080          # prints the URL to open on the phone
"""
from __future__ import annotations

import argparse
import json
import secrets
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

PAGE = Path(__file__).with_name("index.html")
MAX_ABS = {"vx": 1.0, "vy": 1.0, "wz": 2.0}   # sanity bound only; supervisor applies the real limits


class CommandSource:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self._lock = threading.Lock()
        self.cmd, self.t, self.stop, self.seq = (0.0, 0.0, 0.0), None, False, -1
        self.cut = False                         # second STOP press: torque off now (supervisor phone_cut)
        self.state = {"state": "STAND", "reason": "", "cmd": [0, 0, 0]}

    def update(self, msg):
        vals = []
        for k in ("vx", "vy", "wz"):
            v = float(msg.get(k, 0.0))
            if v != v or abs(v) > MAX_ABS[k]:
                raise ValueError(f"{k} out of range")
            vals.append(v)
        seq = int(msg.get("seq", 0))
        with self._lock:
            if seq <= self.seq:                  # stale or reordered (page sends Date.now() ms)
                return False
            self.seq = seq
            self.cmd, self.t = tuple(vals), self.clock()
            self.stop = self.stop or bool(msg.get("stop", False))   # STOP latches until cleared
            self.cut = self.cut or bool(msg.get("cut", False))
            return True

    def latest(self):
        with self._lock:
            return self.cmd, self.t, self.stop

    def clear_stop(self):
        """Person-only, together with Supervisor.reset()."""
        with self._lock:
            self.stop = self.cut = False

    def set_state(self, state, reason, cmd):
        with self._lock:
            self.state = {"state": state, "reason": reason or "", "cmd": [round(c, 3) for c in cmd]}


def make_handler(src: CommandSource, token: str):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _ok(self):
            q = parse_qs(urlparse(self.path).query)
            if q.get("k", [""])[0] != token:
                self.send_error(403)
                return False
            return True

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/manifest.json":
                return self._send(200, json.dumps({"name": "BAEKGU", "short_name": "백구", "display": "standalone",
                                                   "start_url": ".", "background_color": "#111"}).encode(),
                                  "application/manifest+json")
            if not self._ok():
                return
            if path == "/":
                return self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            if path == "/state":
                with src._lock:
                    body = json.dumps(src.state).encode()
                return self._send(200, body, "application/json")
            self.send_error(404)

        def do_POST(self):
            if urlparse(self.path).path != "/cmd":
                return self.send_error(404)
            if not self._ok():
                return None
            try:
                n = min(int(self.headers.get("Content-Length", 0)), 1024)
                src.update(json.loads(self.rfile.read(n) or b"{}"))
            except (ValueError, TypeError, json.JSONDecodeError):
                return self._send(400, b'{"ok":false}', "application/json")
            return self._send(200, b'{"ok":true}', "application/json")
    return H


def serve(src, port=8080, token=None, host="0.0.0.0"):
    token = token or secrets.token_urlsafe(8)
    httpd = ThreadingHTTPServer((host, port), make_handler(src, token))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd, token


def lan_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=8080)
    a = p.parse_args()
    src = CommandSource()
    httpd, token = serve(src, a.port)
    print(f"휴대폰에서 열기 (같은 Wi-Fi): http://{lan_ip()}:{a.port}/?k={token}")
    print("명령만 출력해요 (로봇 연결 없음). Ctrl+C로 종료.")
    try:
        while True:
            cmd, t, stop = src.latest()
            age = "없음" if t is None else f"{time.monotonic() - t:4.2f}s 전"
            print(f"\rvx {cmd[0]:+.2f}  vy {cmd[1]:+.2f}  wz {cmd[2]:+.2f}  STOP {'예' if stop else '아니오'}  수신 {age}   ",
                  end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        httpd.shutdown()
        print()


if __name__ == "__main__":
    main()
