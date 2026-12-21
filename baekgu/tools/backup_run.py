#!/usr/bin/env python3
"""Archive a local Isaac Lab run and its available source provenance. No upload."""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import subprocess
import tarfile
import tempfile
from datetime import datetime, timezone

def git(repo, *args):
    return subprocess.check_output(["git", "-C", str(repo), *args])

def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()

def add_bytes(tar, name, data):
    member = tarfile.TarInfo(name)
    member.size = len(data)
    member.mode = 0o600
    tar.addfile(member, io.BytesIO(data))

def backup(repo, run, out):
    repo, run, out = (Path(p).expanduser().resolve() for p in (repo, run, out))
    if Path(git(repo, "rev-parse", "--show-toplevel").decode().strip()) != repo:
        raise ValueError("--repo must be the Git repository root")
    if not run.is_dir() or not run.is_relative_to(repo / "isaac_lab/runs"):
        raise ValueError("--run must be an existing run directory under isaac_lab/runs")
    if out.is_relative_to(repo):
        raise ValueError("--out must be outside the Git repository")
    if not any(p.is_file() for p in run.glob("model_*.pt")):
        raise ValueError("no model_*.pt checkpoint in the selected run")
    out.mkdir(parents=True, exist_ok=True)
    sha = git(repo, "rev-parse", "HEAD").decode().strip()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    name = f"baekgu-{run.name}-{sha[:12]}-{stamp}.tar.gz"
    archive = out / name
    checksum = out / (name + ".sha256")
    if archive.exists() or checksum.exists():
        raise FileExistsError("backup destination already exists")
    provenance = {
        "schema": 1, "created_utc": stamp, "commit": sha,
        "run_relative_path": str(run.relative_to(repo)),
        "status": "ARCHIVED_NOT_RUNTIME_VERIFIED",
        "note": "Captured current checkout, not proof of the source used for training. "
                "Keep private until contents and distribution rights are reviewed.",
    }
    with tempfile.NamedTemporaryFile(dir=out, prefix=".baekgu-", delete=False) as temp:
        tmp = Path(temp.name)
    try:
        with tarfile.open(tmp, "w:gz", dereference=False) as tar:
            tar.add(run, arcname="run")
            add_bytes(tar, "provenance/manifest.json", json.dumps(provenance, indent=2).encode())
            add_bytes(tar, "provenance/git-status.txt", git(repo, "status", "--porcelain=v1"))
            add_bytes(tar, "provenance/source.diff", git(repo, "diff", "--binary", "HEAD", "--", "isaac_lab", "simulation", "baekgu"))
            for rel in ("isaac_lab/flat_env_cfg.py", "isaac_lab/yertle_cfg.py",
                        "isaac_lab/gait_prior.py", "simulation/yertle.urdf",
                        "simulation/usd"):
                path = repo / rel
                if path.exists():
                    tar.add(path, arcname=f"source/{rel}")
        sha256 = digest(tmp)
        # Exclusive creation: never replace an existing backup.
        os.link(tmp, archive)
        try:
            with checksum.open("x", encoding="utf-8") as f:
                f.write(f"{sha256}  {name}\n")
        except Exception:
            archive.unlink()
            raise
    finally:
        tmp.unlink(missing_ok=True)
    return archive, checksum

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", default=".")
    parser.add_argument("--run", required=True, help="exact completed run directory")
    parser.add_argument("--out", required=True, help="private destination outside repository")
    args = parser.parse_args()
    try:
        archive, checksum = backup(args.repo, args.run, args.out)
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f"backup failed: {exc}\n")
    print(archive)
    print(checksum)
    print("Copy both files to another private device; verify checksum there. No upload performed.")

if __name__ == "__main__":
    main()
