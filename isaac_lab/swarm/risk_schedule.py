"""Ubuntu scheduler, Korea Standard Time. Run with system Python."""
import argparse
import fcntl
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from datetime import date, datetime, timedelta, timezone
from pathlib import Path

KST = timezone(timedelta(hours=9))
START = date(2026, 12, 30)
DAY_END = date(2027, 1, 5)
FINISH = date(2027, 4, 5)
HOME = Path.home()
ROOT = Path(__file__).resolve().parents[2]
OUT = HOME / "BAEKGU" / "risk"
LAB = HOME / "nvidia_dli/IsaacLab/isaaclab.sh"
POLICY = HOME / "policy_mjlab4"
USD = HOME / "baekgu-repo/simulation/usd/yertle.usd"
HASHES = {
    POLICY / "policy.json": "6f2cca120617b896e6d1ec0241a086373509583601f2629f62b5f81d24e1c87e",
    POLICY / "policy.npz": "faf1d0a77682ce79ce7016f07d8186584a1c9a17a23f6ccbc6e1e6fd177f15df",
    USD: "a7b5e51ee083e4915bcf1d47f8ef57b0db4dfa0de5cf90465a2e4e2995fb2167",
}


def now():
    return datetime.now(KST)


def window(t, finish=FINISH):
    day = t.date()
    if day < START or day > finish or (day == finish and t.hour >= 9):
        return None
    if t.hour < 9 and day > START:
        return "night", t.replace(hour=9, minute=0, second=0, microsecond=0)
    if 9 <= t.hour < 16 and day <= DAY_END:
        return "day", t.replace(hour=16, minute=0, second=0, microsecond=0)
    if t.hour >= 22:
        return "night", (t + timedelta(days=1)).replace(hour=9, minute=0, second=0, microsecond=0)
    return None


def query(*args):
    return subprocess.check_output(args, text=True, cwd=ROOT, timeout=15).strip()


def inputs():
    if not os.access(LAB, os.X_OK):
        raise RuntimeError(f"Isaac Lab missing: {LAB}")
    for path, expected in HASHES.items():
        with path.open("rb") as f:
            if hashlib.file_digest(f, "sha256").hexdigest() != expected:
                raise RuntimeError(f"unexpected input: {path}")
    if query("git", "status", "--porcelain", "--untracked-files=no"):
        raise RuntimeError("tracked changes in experiment worktree")
    return query("git", "rev-parse", "HEAD")


def ready():
    if shutil.disk_usage(OUT).free < 20 * 2**30:
        return "disk below 20 GiB"
    if int(query("nvidia-smi", "-i", "0", "--query-gpu=memory.free",
                 "--format=csv,noheader,nounits")) < 6000:
        return "GPU free memory below 6000 MiB"
    for line in query("nvidia-smi", "-i", "0", "--query-compute-apps=process_name",
                      "--format=csv,noheader").splitlines():
        if "rustdesk" not in line.lower():
            return f"GPU busy: {line}"
    return ""


def run(cmd, folder, deadline):
    with (folder / "worker.log").open("x") as log:
        p = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                             start_new_session=True)
        try:
            while p.poll() is None:
                remaining = (deadline - now()).total_seconds()
                if remaining <= 20:
                    return "cutoff"
                time.sleep(min(2, remaining - 20))
            return "done" if p.returncode == 0 else "failed"
        finally:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                    until = time.monotonic() + min(12, max(0, (deadline-now()).total_seconds()-2))
                    while time.monotonic() < until:
                        p.poll()
                        os.killpg(p.pid, 0)
                        time.sleep(0.25)
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.wait()


def review():
    recent = sorted(OUT.glob("*/status.json"))
    if not recent:
        print("아직 종료된 회차가 없습니다. journalctl --user -u baekgu-risk -n 20")
    for file in recent[-12:]:
        s = json.loads(file.read_text())
        print(s["ended"], s["trial"], s["status"], end=" ")
        if s["status"] == "done":
            r = json.loads((file.parent / "result.json").read_text())
            m, test = r["model"], r["test"]
            print(f'+{r["extra_kg"]}kg drop={test["drop"]} falls={test["falls"]}/{test["worlds"]}',
                  f'trained={m["trained"]} recall={m.get("recall")} FPR={m.get("false_alarm")}')
        else:
            print(file.parent / "worker.log")


def schedule(finish):
    os.umask(0o077)
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        done = [json.loads(p.read_text()) for p in OUT.glob("*/status.json")]
        trial = 1 + max((s["trial"] for s in done if s["status"] == "done"), default=-1)
        failures = 0
        while now().date() < finish or (now().date() == finish and now().hour < 9):
            t = now()
            slot = window(t, finish)
            if not slot or (slot[1]-t).total_seconds() < 180:
                time.sleep(15)
                continue
            kind, end = slot
            why = ready()
            if why:
                print("WAIT", why, flush=True)
                time.sleep(120)
                continue
            commit = inputs()
            if (end-now()).total_seconds() < 180:
                continue
            folder = OUT / f"{t:%Y%m%d-%H%M%S}-{kind}-{trial:06}"
            folder.mkdir()
            cmd = [str(LAB), "-p", "isaac_lab/swarm/fall_risk.py", "--headless",
                   "--policy", str(POLICY), "--usd", str(USD), "--out", str(folder),
                   "--trial", str(trial)]
            meta = dict(commit=commit, started=t.isoformat(), trial=trial, window=kind,
                        hashes={p.name: h for p, h in HASHES.items()}, command=cmd)
            (folder / "start.json").write_text(json.dumps(meta))
            print("START", folder, flush=True)
            limit = min(end, now() + timedelta(minutes=40))
            status = run(cmd, folder, limit)
            if status == "cutoff" and limit < end:
                status = "timeout"
            if status == "done":
                try:
                    result = json.loads((folder / "result.json").read_text())
                    if (result["trial"] != trial or result["train"]["worlds"] != 96
                            or result["test"]["worlds"] != 32
                            or (result["model"]["trained"] and not (folder / "risk.pt").is_file())):
                        raise ValueError("invalid result")
                except (OSError, KeyError, ValueError, TypeError):
                    status = "failed"
            print(status, folder, flush=True)
            tmp = folder / "status.tmp"
            tmp.write_text(json.dumps(dict(trial=trial, status=status, ended=now().isoformat())))
            tmp.rename(folder / "status.json")
            if status == "done":
                trial += 1
                failures = 0
            elif status != "cutoff":
                failures += 1
                if failures >= 2:
                    raise RuntimeError(f"two failed trials, inspect {folder}/worker.log")
                time.sleep(60)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["run", "review", "check"])
    parser.add_argument("--finish", type=date.fromisoformat, default=FINISH)
    args = parser.parse_args()
    if args.mode == "review":
        review()
    elif args.mode == "check":
        print(now(), window(now(), args.finish), inputs())
        OUT.mkdir(mode=0o700, parents=True, exist_ok=True)
        print(ready() or "READY")
    else:
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
        schedule(args.finish)
