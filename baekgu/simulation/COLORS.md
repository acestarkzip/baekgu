# BAEKGU shell color (white)

## Fixed robot colors (2026-12-21, project rule)

Each robot has a fixed shell color in its own URDF next to the baseline, so the mesh paths
work unchanged:

| URDF | Robot | Shell RGBA |
|---|---|---|
| `simulation/baekgu.urdf` | 백구 BAEKGU | white `0.96 0.96 0.96 1` |
| `simulation/hwanggu.urdf` | 황구 HWANGGU | yellow `0.80 0.46 0.08 1` |
| `simulation/heukgu.urdf` | 흑구 HEUKGU | black `0.025 0.025 0.025 1` |

`simulation/yertle.urdf` stays the original green Yertle baseline. The three files differ
from it only in the shell color line; check with
`python3 baekgu/simulation/check_fixed_colors.py` (prints `FIXED_COLOR_CHECK=PASS`).
BAEKGU simulation work starts from `baekgu.urdf` (see docs/REPRODUCIBILITY.md). If the
baseline URDF ever changes, regenerate the three files and re-run the check.

## Generated variants (earlier method)

The original Yertle green shell is retained in the baseline URDF. The derivative
uses white RGBA `0.96 0.96 0.96 1`. Only the unique shell visual material changes;
mesh hashes, joint definitions, mass/inertia and collision geometry are checked
against the input URDF. Reuses the color generator from
`baseline/isaac-trio-joy-20261218` with an explicit local source option.

## Ubuntu: generate and preview after training has stopped

Use the exact local URDF and converter options used for the trained policy.
Do not replace an existing generated USD or checkpoint. If those settings
are unknown, resolve them before comparing physics.

```bash
cd ~/baekgu-repo
LAB="$HOME/nvidia_dli/IsaacLab"
mkdir -p "$HOME/baekgu_runs"
RUN=$(mktemp -d "$HOME/baekgu_runs/white_XXXXXX")
# Fetch only; do not merge into a dirty training checkout.
git fetch origin main
git show origin/main:baekgu/simulation/generate_colors.py > "$RUN/generate_colors.py"
python3 "$RUN/generate_colors.py" --source "$PWD/simulation/yertle.urdf" --out "$RUN/models" --color baekgu
```

If the generator prints `COLOR_ONLY_CHECK=PASS`, convert with the same
options as your previous training asset (the inherited README uses
`--merge-joints --headless`):

```bash
"$LAB/isaaclab.sh" -p "$LAB/scripts/tools/convert_urdf.py" \
  "$RUN/models/baekgu.urdf" "$RUN/baekgu_white.usd" --merge-joints --headless
test -s "$RUN/baekgu_white.usd" && printf 'White USD: %s\n' "$RUN/baekgu_white.usd"
```

A synced checkout supports the opt-in environment variable
`BAEKGU_USD_PATH` in `isaac_lab/yertle_cfg.py`. The original USD remains the
fallback. For a dirty local checkout do not overwrite its config with the
remote file; add only the environment override after inspecting the existing
path definition, or use a separate worktree for an independently configured run.

Set the exact trusted checkpoint path and preview one robot without training:

```bash
# CHECKPOINT must be the exact, locally selected model_*.pt from the completed run.
BAEKGU_USD_PATH="$RUN/baekgu_white.usd" "$LAB/isaaclab.sh" -p isaac_lab/play.py \
  --task flat --checkpoint "$CHECKPOINT" --num_envs 1
```

Confirm the white shell and compare the imported joint axes, limits, drive
settings, collisions and policy replay against the original training USD
before using the derivative for evaluation or training. The URDF structural
check is not a runtime physics equivalence test. A cosmetic change alone
does not require retraining a state-observation policy.

## Record

- What: add reusable white shell derivative and opt-in USD path.
- Problem/cause: upstream shell uses the named green visual material.
- Improvement: change only its RGBA; save a separate generated model.
- Verification: local standard-library fixture test checked the real baseline
  URDF structure with a modified mass and fixture mesh files, source preservation,
  and rejection of ambiguous green usage / in-repo output. Isaac Sim import,
  actual local training asset equivalence and policy replay: NOT_RUN.
