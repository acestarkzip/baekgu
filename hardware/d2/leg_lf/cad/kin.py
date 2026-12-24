# ruff: noqa: F401,F403,F405,F811
import sys,json,numpy as np
from paths import STEP_D
sys.path.insert(0,str(STEP_D))
import model as M
from validation_helpers import poses
D2=np.array(json.load(open(STEP_D/'candidates.json'))['D2'])
def pose(th,kn): return {k:np.array(v) for k,v in poses(D2,th,kn).items()}
