# ruff: noqa: F401,F403,F405,F811
"""Paths. Set STS3215_STEP to SO-ARM100 (commit 141aea7) STEP/SO100/STS3215_03a.step (Apache-2.0, not stored here)."""
import os
from pathlib import Path
HERE=Path(__file__).resolve().parent
LEG=HERE.parent
REPO=LEG.parents[2]
WORK=HERE/'work'                       # git-ignored intermediate files
YERTLE_STEP=REPO/'yertle/design/CAD/Yertle_Single_v2.step'
STEP_D=REPO/'experiments/gait-c018/linkage/step_d'
SERVO_STEP=os.environ.get('STS3215_STEP',str(WORK/'STS3215_03a.step'))
