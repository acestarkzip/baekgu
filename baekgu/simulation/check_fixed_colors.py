"""Check the fixed-color robot URDFs against the Yertle baseline (standard library only).

    python3 baekgu/simulation/check_fixed_colors.py

simulation/baekgu.urdf (white), hwanggu.urdf (yellow) and heukgu.urdf (black) must equal
simulation/yertle.urdf line for line except the shell material colour, which must match
COLORS in generate_colors.py. Prints FIXED_COLOR_CHECK=PASS or exits non-zero.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from generate_colors import COLORS  # noqa: E402

SIM = Path(__file__).resolve().parents[2] / "simulation"
base = (SIM / "yertle.urdf").read_text().splitlines()
ok = True
for name, rgba in COLORS.items():
    lines = (SIM / f"{name}.urdf").read_text().splitlines()
    diff = [i for i, (a, b) in enumerate(zip(base, lines)) if a != b]
    good = (len(lines) == len(base) and len(diff) == 1
            and base[diff[0] - 1].strip() == '<material name="green">'
            and lines[diff[0]].strip() == f'<color rgba="{rgba}" />')
    print(f"{name}.urdf: {'OK' if good else 'FAIL'} ({rgba})")
    ok &= good
print("FIXED_COLOR_CHECK=" + ("PASS" if ok else "FAIL"))
sys.exit(0 if ok else 1)
