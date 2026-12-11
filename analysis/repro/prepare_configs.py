#!/usr/bin/env python3
"""Materialize C3 matrix inputs; never modify repository default YAML."""
import json
from pathlib import Path
import yaml

BASE = Path('analysis/repro')
raw = yaml.safe_load(Path('configs/realism.yaml').read_text())
for seed in (123, 456, 789):
    variant = dict(raw, seed=seed)
    (BASE/'configs'/f'seed_{seed}.yaml').write_text(yaml.safe_dump(variant, sort_keys=False))
sway = []
for amp, hz in ((.15, .5), (.2, 1.)):
    for scale in (0,1,2):
        spec = dict(name=f'sway_a{amp}_f{hz}_s{scale}', duration=24, scenario='manual_sway', amp=amp, hz=hz)
        if scale:
            spec.update(config='configs/realism.yaml',scale=scale)
        sway.append(spec)
(BASE/'sway.json').write_text(json.dumps(sway,indent=2)+'\n')
hold = [dict(name=f'hold_s{s}_seed{seed}',duration=60,scenario='manual_hold',scale=s,
             config=f'analysis/repro/configs/seed_{seed}.yaml') for s in (1,2) for seed in (123,456,789)]
(BASE/'hold.json').write_text(json.dumps(hold,indent=2)+'\n')
