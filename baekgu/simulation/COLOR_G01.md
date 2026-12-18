# BAEKGU color variants and G01 smoke

Original Yertle assets and upstream training code remain unchanged. The green
shell is the URDF's named material, not a selection highlight. White is the
default derivative; yellow (HWANGGU) and black (HEUKGU) are optional shell colors.
The frame, leg materials, geometry and robot name remain as upstream.

From this repository root, in an existing Ubuntu Isaac Lab 2.3.2 / Sim 5.1 setup:

```bash
REPO="$PWD"
LAB="$HOME/nvidia_dli/IsaacLab"
RUN=$(mktemp -d "$HOME/baekgu_runs/g01_XXXXXX")
python3 baekgu/simulation/generate_colors.py --out "$RUN/models"
cd "$LAB"
./isaaclab.sh -p scripts/tools/convert_urdf.py "$RUN/models/baekgu.urdf" "$RUN/baekgu_white.usd" --joint-stiffness 100.0 --joint-damping 1.0 --joint-target-type position --headless
./isaaclab.sh -p "$REPO/baekgu/simulation/g01_smoke.py" --usd "$RUN/baekgu_white.usd" --log "$RUN/joints.csv" --mode joints
```

Create the parent directory with `mkdir -p ~/baekgu_runs` first. Close any other
Isaac Sim instance. After visually confirming white shell and JOINT_SMOKE PASS
12/12, run the free-base diagnostic:

```bash
./isaaclab.sh -p "$REPO/baekgu/simulation/g01_smoke.py" --usd "$RUN/baekgu_white.usd" --log "$RUN/stand.csv" --mode stand
```

Use `--color all` in the generator to prepare three URDFs in a NEW external
directory. Convert each to its own USD. Keep the original name and material ID
for compatibility. No physics or geometry edits are made by the generator.
Its manifest verifies XML structural equality except for the color and source
mesh hashes. Actual color rendering and imported physics must be confirmed.

The diagnostic uses inherited pose (shoulder 0, thigh -0.6, shin 0.9 rad),
stiffness 25, damping 0.5, effort cap 3 Nm and velocity cap 10 rad/s; these are
simulation assumptions, not measured motor specifications. Fixed-base test uses
a +0.10 rad command per joint and records direction and final tracking error.
Free-base test runs one 30-second trial, records joint state, height and
roll/pitch, and checks provisional fall and stability thresholds. It does not
test unintended contact or complete the 10-trial G01 gate. No hardware
communication or procurement. No runtime PASS is claimed before Ubuntu logs.
