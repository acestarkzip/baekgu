#!/usr/bin/env python3
"""BAEKGU phone teleop server: standard library only, no hardware access.

Serves a one-page phone controller on the local network and keeps the latest command.
  GET  /?k=<token>      controller page (joystick, turn slider, STOP)
  POST /cmd?k=<token>   {"vx","vy","wz","stop","cut","seq"} sent by the page every 50 ms while open
                        (seq = sender clock in ms, so older packets are dropped; a STOP is never dropped)
                        answers {"ok","stop","cut"}: what is latched here, so the page can stop resending
  GET  /state?k=<token> robot state for the page (supervisor state, reason, command in use, and "body" once
                        set_body() was called: body_state.BodyState.snapshot(), what the 12 servos report)
  GET  /replay?k=<token> page that draws the last 30 s before a stop, GET /replay.json its numbers (set_replay())
  POST /do?k=<token>    {"do": "check" | "soft" | "firm"}: asks the loop for the check before walking or for soft legs. Only
                        served when the loop offers them (set_tools()); the loop collects them with take() and may refuse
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
REPLAY_PAGE = Path(__file__).with_name("replay.html")
REQUESTS = ("check", "soft", "firm")
MAX_ABS = {"vx": 1.0, "vy": 1.0, "wz": 2.0}   # sanity bound only; supervisor applies the real limits


class CommandSource:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self._lock = threading.Lock()
        self.cmd, self.t, self.stop, self.seq = (0.0, 0.0, 0.0), None, False, -1
        self.cut = False                         # second STOP press: torque off now (supervisor phone_cut)
        self.wait_neutral = False                # after clear_stop: hold zero until the joystick is released
        self.state = {"state": "STAND", "reason": "", "cmd": [0, 0, 0]}
        self.tools = self.replay = None          # tools: dict(check=SelfCheck.snapshot(), soft=bool, side=can it step sideways) or None = not offered
        self.asked = []
        self.body = self.view = None             # view: "live" or "demo" = body screen only, nothing can be driven

    def update(self, msg):
        cut = bool(msg.get("cut", False))
        if cut or msg.get("stop", False):        # before every check: an old seq (second phone with a slow
            with self._lock:                     # clock) or a bad value must not lose a STOP press
                self.stop, self.cut = True, self.cut or cut      # latches until clear_stop()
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
            if self.wait_neutral:
                self.wait_neutral = any(vals)
                vals = [0.0, 0.0, 0.0]
            self.cmd, self.t = tuple(vals), self.clock()
            return True

    def latest(self):
        with self._lock:
            return self.cmd, self.t, self.stop

    def clear_stop(self):
        """Person-only, at the robot computer after checking the robot, together with Supervisor.reset().
        The phone page cannot do this. A joystick still held at that moment does not move the robot:
        commands stay zero until the page has sent zero once."""
        with self._lock:
            self.stop = self.cut = False
            self.cmd, self.wait_neutral = (0.0, 0.0, 0.0), True

    def ask(self, what):
        with self._lock:
            if self.tools is None or what not in REQUESTS:
                return False
            if what not in self.asked:
                self.asked.append(what)
            return True

    def take(self):
        """What the person asked for on the phone since the last call, in order."""
        with self._lock:
            asked, self.asked = self.asked, []
            return asked

    def set_tools(self, tools):
        with self._lock:
            self.tools = tools

    def set_replay(self, replay):
        with self._lock:
            self.replay = replay

    def set_state(self, state, reason, cmd):
        with self._lock:
            self.state = {"state": state, "reason": reason or "", "cmd": [round(c, 3) for c in cmd]}

    def set_body(self, snapshot, view=None):
        with self._lock:
            self.body, self.view = snapshot, view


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
                    body = json.dumps(dict(src.state, body=src.body, view=src.view, tools=src.tools, replay=src.replay is not None)).encode()
                return self._send(200, body, "application/json")
            if path == "/replay":
                return self._send(200, REPLAY_PAGE.read_bytes(), "text/html; charset=utf-8")
            if path == "/replay.json":
                with src._lock:
                    replay = src.replay
                return self._send(200, json.dumps(replay).encode(), "application/json")
            self.send_error(404)

        def do_POST(self):
            path = urlparse(self.path).path
            if path not in ("/cmd", "/do"):
                return self.send_error(404)
            if not self._ok():
                return None
            try:
                n = min(int(self.headers.get("Content-Length", 0)), 1024)
                msg = json.loads(self.rfile.read(n) or b"{}")
                if path == "/do":
                    ok = isinstance(msg, dict) and src.ask(msg.get("do"))
                    return self._answer(200 if ok else 400, ok)
                src.update(msg)
            except (ValueError, TypeError, json.JSONDecodeError):
                return self._answer(400, False)
            return self._answer(200, True)

        def _answer(self, code, ok):
            with src._lock:
                body = json.dumps({"ok": ok, "stop": src.stop, "cut": src.cut}).encode()
            self._send(code, body, "application/json")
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
