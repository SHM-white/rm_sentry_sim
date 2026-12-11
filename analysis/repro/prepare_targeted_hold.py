#!/usr/bin/env python3
"""Four bounded C0-directed hold trials, after six scale/seed runs fail."""
import copy
import json
from pathlib import Path
import yaml

BASE=Path('analysis/repro')
raw=yaml.safe_load(Path('configs/realism.yaml').read_text())
# Eliminate RC offset as an explanation in these differential physical trials.
raw['rc']={k:0 for k in raw['rc']}
variants={}
for name,bias in [('head_drift_pos',.01),('head_drift_neg',-.01)]:
    r=copy.deepcopy(raw)
    r['head_yaw_drift_rad_s']=bias
    variants[name]=r
r=copy.deepcopy(raw);r['big_yaw']['stiction_nm']=1.0;variants['big_stiction_1nm']=r
r=copy.deepcopy(raw);r['big_yaw']['cmd_delay_ms']=10;r['big_yaw']['fb_delay_ms']=10;variants['big_can_10ms']=r
for name,r in variants.items():
    (BASE/'configs'/f'{name}.yaml').write_text(yaml.safe_dump(r,sort_keys=False))
matrix=[dict(name='hold_'+n,duration=60,scenario='manual_hold',config=f'analysis/repro/configs/{n}.yaml') for n in variants]
(BASE/'hold_targeted.json').write_text(json.dumps(matrix,indent=2)+'\n')
