"""Generate cosmetic Yertle derivatives outside the source repository.

Python standard library only. Original CAD, URDF and meshes are read-only.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "simulation" / "yertle.urdf"
COLORS = {
    "baekgu": "0.96 0.96 0.96 1",
    "hwanggu": "0.80 0.46 0.08 1",
    "heukgu": "0.025 0.025 0.025 1",
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def generate(out, names, source=SOURCE):
    source = source.expanduser().resolve()
    repo = source.parent.parent
    out = out.expanduser().resolve()
    if out == repo or repo in out.parents:
        raise ValueError("Use an output directory outside the repository")
    original = source.read_bytes()
    baseline = ET.fromstring(original)
    shell = baseline.find("./link[@name='frame']/visual/material")
    color = baseline.find("./material[@name='green']/color")
    if shell is None or shell.get("name") != "green" or color is None:
        raise ValueError("Unexpected upstream shell material; inspect before editing")
    uses = [m for m in baseline.findall("./link/visual/material") if m.get("name") == "green"]
    if len(uses) != 1 or uses[0] is not shell:
        raise ValueError("Green material is not unique to the body shell")
    if len(baseline.findall("./joint[@type='revolute']")) != 12:
        raise ValueError("Expected 12 revolute joints")
    meshes = sorted({m.get("filename") for m in baseline.iter("mesh")})
    for mesh in meshes:
        p = (source.parent / mesh).resolve()
        if not p.is_file() or not p.is_relative_to(source.parent / "meshes"):
            raise ValueError(f"Unexpected or missing mesh: {mesh}")
    out.mkdir(parents=True, exist_ok=False)
    shutil.copytree(source.parent / "meshes", out / "meshes")
    for mesh in meshes:
        if digest(source.parent / mesh) != digest(out / mesh):
            raise RuntimeError(f"Mesh hash mismatch: {mesh}")
    records = {}
    for name in names:
        root = ET.fromstring(original)
        node = root.find("./material[@name='green']/color")
        node.set("rgba", COLORS[name])
        target = out / f"{name}.urdf"
        ET.ElementTree(root).write(target, encoding="utf-8", xml_declaration=True)
        check = ET.parse(target).getroot()
        check.find("./material[@name='green']/color").set("rgba", color.get("rgba"))
        if ET.tostring(check) != ET.tostring(baseline):
            raise RuntimeError("Non-cosmetic URDF difference detected")
        records[name] = {"rgba": COLORS[name], "urdf_sha256": digest(target)}
        print(f"GENERATED {target}")
    if source.read_bytes() != original:
        raise RuntimeError("Source changed during generation")
    manifest = {"source_sha256": digest(source), "mesh_sha256": {
        mesh: digest(out / mesh) for mesh in meshes
    }, "variants": records, "structural_comparison": "PASS",
        "runtime_visual_and_physics": "NOT_RUN"}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print("COLOR_ONLY_CHECK=PASS; runtime validation NOT_RUN")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="New external output directory")
    parser.add_argument("--source", type=Path, default=SOURCE, help="Current local URDF; original is read-only")
    parser.add_argument("--color", choices=[*COLORS, "all"], default="baekgu")
    args = parser.parse_args()
    generate(args.out, list(COLORS) if args.color == "all" else [args.color], args.source)


if __name__ == "__main__":
    main()
