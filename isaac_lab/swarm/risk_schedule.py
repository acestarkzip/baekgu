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


def evening_flag(day):
    return OUT / f"evening-{day.isoformat()}.enabled"


def evening(action, t, finish):
    flag = evening_flag(t.date())
    if action == "evening-on":
        end = t.replace(hour=22, minute=0, second=0, microsecond=0)
        if not START <= t.date() < finish or (end - t).total_seconds() <= 180:
            raise SystemExit("오늘 저녁에 새 회차를 시작할 수 없습니다. 다음 날 자동 예약되지 않습니다.")
        OUT.mkdir(mode=0o700, parents=True, exist_ok=True)
        flag.touch(mode=0o600, exist_ok=True)
    elif action == "evening-off":
        flag.unlink(missing_ok=True)
        print("진행 중인 회차는 유지합니다. 22시 자동 일정은 그대로입니다.")
    enabled = START <= t.date() < finish and t.hour < 22 and flag.is_file()
    print(t.date(), "KST 16:00~22:00", "ON" if enabled else "OFF")
    print("서비스 확인: systemctl --user is-active baekgu-risk")


def window(t, finish=FINISH):
    day = t.date()
    if day < START or day > finish or (day == finish and t.hour >= 9):
        return None
    if t.hour < 9 and day > START:
        return "night", t.replace(hour=9, minute=0, second=0, microsecond=0)
    if 9 <= t.hour < 16 and day <= DAY_END:
        return "day", t.replace(hour=16, minute=0, second=0, microsecond=0)
    if 16 <= t.hour < 22 and evening_flag(day).is_file():
        return "evening", t.replace(hour=22, minute=0, second=0, microsecond=0)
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


def telemetry():
    return list(map(int, query("nvidia-smi", "-i", "0",
                               "--query-gpu=memory.free,utilization.gpu,temperature.gpu",
                               "--format=csv,noheader,nounits").split(",")))


def choose(history):
    """Compare end-to-end throughput on identical pilot conditions, outside research runs."""
    pilots = {r["worlds"]: r for r in history if r.get("pilot") and r["status"] != "cutoff"}
    best = None
    for n in (128, 256, 512, 1024, 2048, 4096):
        if n not in pilots:
            return n, True
        row = pilots[n]
        if row["status"] != "done" or row["min_free"] < 1200:
            break
        if not best or row["worlds_per_s"] > best["worlds_per_s"]:
            best = row
        if row["min_free"] < 3000:
            break
    if not best:
        raise RuntimeError("128-world pilot failed or insufficient VRAM margin. Inspect worker.log and gpu.csv")
    return best["worlds"], False


def physics_warning(log):
    # PhysX can drop contacts or pairs without terminating the process.
    with log.open(errors="replace") as lines:
        for line in lines:
            msg = line.lower()
            if ("physx" in msg or "pxg" in msg) and any(
                    key in msg for key in ("overflow", "buffer full", "please increase",
                                           "out of memory", "dropped contacts", "missed interactions")):
                return True
    return False


def run(cmd, folder, deadline, stats=None):
    with (folder / "worker.log").open("x") as log:
        p = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                             start_new_session=True)
        try:
            next_sample = 0
            while p.poll() is None:
                remaining = (deadline - now()).total_seconds()
                if remaining <= 20:
                    return "cutoff"
                if stats is not None and time.monotonic() >= next_sample:
                    free, util, temp = telemetry()
                    stats["min_free"] = min(stats["min_free"], free)
                    with (folder / "gpu.csv").open("a") as gpu:
                        print(now().isoformat(), free, util, temp, sep=",", file=gpu)
                    if free < 800:
                        return "low_vram"
                    next_sample = time.monotonic() + 5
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
        print(s["ended"], "pilot" if s.get("pilot") else s["trial"], s["status"],
              s.get("worlds"), "worlds", s.get("worlds_per_s"), "worlds/s", end=" ")
        if s["status"] == "done":
            r = json.loads((file.parent / "result.json").read_text())
            m, test = r["model"], r["test"]
            print(f'+{r["extra_kg"]}kg drop={test["drop"]} falls={test["falls"]}/{test["worlds"]}',
                  f'trained={m["trained"]} recall={m.get("recall")} FPR={m.get("false_alarm")}')
            if "timing" in s:
                print("  ", s["timing"])
        else:
            print(file.parent / "worker.log")


def schedule(finish):
    os.umask(0o077)
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        done = [json.loads(p.read_text()) for p in OUT.glob("*/status.json")]
        done = [r for r in done if not (r.get("pilot") and r["worlds"] == 128 and (r["status"] != "done" or r["min_free"] < 1200))]
        trial = 1 + max((s["trial"] for s in done if s["status"] == "done" and not s.get("pilot")), default=-1)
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
            current = now()
            if window(current, finish) != slot or (end-current).total_seconds() < 180:
                continue
            worlds, pilot = choose(done)
            job = 600000 if pilot else trial
            folder = OUT / f"{t:%Y%m%d-%H%M%S}-{kind}-{job:06}-{worlds}"
            folder.mkdir()
            cmd = [str(LAB), "-p", "isaac_lab/swarm/fall_risk.py", "--headless",
                   "--policy", str(POLICY), "--usd", str(USD), "--out", str(folder),
                   "--trial", str(job), "--worlds", str(worlds)]
            meta = dict(commit=commit, started=t.isoformat(), trial=job, pilot=pilot, worlds=worlds, window=kind,
                        hashes={p.name: h for p, h in HASHES.items()}, command=cmd)
            (folder / "start.json").write_text(json.dumps(meta))
            print("START", folder, flush=True)
            limit = min(end, now() + timedelta(minutes=40))
            started = time.monotonic()
            stats = dict(trial=job, pilot=pilot, worlds=worlds, min_free=telemetry()[0])
            (folder / "gpu.csv").write_text("KST,free_MiB,util_percent,temp_C\n")
            status = run(cmd, folder, limit, stats)
            duration = time.monotonic() - started
            stats["elapsed_s"] = round(duration, 3)
            if status == "cutoff" and limit < end:
                status = "timeout"
            if status == "done" and physics_warning(folder / "worker.log"):
                status = "physics_capacity"
            if status == "done":
                try:
                    result = json.loads((folder / "result.json").read_text())
                    stats["timing"] = result["timing"]
                    if (result["trial"] != job or result["worlds"] != worlds
                            or result["train"]["worlds"] != worlds * 3 // 4
                            or result["test"]["worlds"] != worlds // 4
                            or (result["model"]["trained"] and not (folder / "risk.pt").is_file())):
                        raise ValueError("invalid result")
                except (OSError, KeyError, ValueError, TypeError):
                    status = "failed"
            if status == "done":
                stats["worlds_per_s"] = round(worlds / duration, 5)
            stats.update(status=status, ended=now().isoformat())
            print(stats, folder, flush=True)
            tmp = folder / "status.tmp"
            tmp.write_text(json.dumps(stats))
            tmp.rename(folder / "status.json")
            if pilot:
                done.append(stats)
                continue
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
    parser.add_argument("mode", choices=["run", "review", "check", "evening-on", "evening-off", "evening-status"])
    parser.add_argument("--finish", type=date.fromisoformat, default=FINISH)
    args = parser.parse_args()
    if args.mode.startswith("evening-"):
        evening(args.mode, now(), args.finish)
    elif args.mode == "review":
        review()
    elif args.mode == "check":
        print(now(), window(now(), args.finish), inputs())
        OUT.mkdir(mode=0o700, parents=True, exist_ok=True)
        print(ready() or "READY")
    else:
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
        schedule(args.finish)
