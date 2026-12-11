#!/usr/bin/env python3
"""Serial C3 experiment runner. Every attempted HIL run is appended to runs.jsonl."""
import argparse
import csv
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'analysis/repro/out'
PYTHON = ROOT / '.venv/bin/python'
LEDGER = OUT / 'runs.jsonl'


def processes():
    found = []
    # pgrep is the requested preflight; verify argv to exclude shells/editors.
    probe = subprocess.run(['pgrep', '-f', 'sim/run_hil.py|zephyr.exe'], capture_output=True, text=True)
    for pid in probe.stdout.split():
        try:
            argv = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
            if any(a.decode(errors='replace').endswith('sim/run_hil.py') or
                   a.decode(errors='replace').startswith(str(ROOT / 'build_fw')) and a.endswith(b'zephyr.exe') for a in argv):
                found.append(int(pid))
        except FileNotFoundError:
            pass
    return found


def run(spec):
    OUT.mkdir(parents=True, exist_ok=True)
    records = [json.loads(s) for s in LEDGER.read_text().splitlines()] if LEDGER.exists() else []
    starts = [r for r in records if r['event'] == 'start']
    if len(starts) >= 24:
        raise RuntimeError('24-run limit reached')
    if any(r['name'] == spec['name'] for r in starts):
        raise RuntimeError('Existing attempt: ' + spec['name'])
    if processes():
        raise RuntimeError('HIL/Zephyr still running: ' + str(processes()))
    name = spec['name']
    path = OUT / (name + '.csv')
    cmd = [str(PYTHON), 'sim/run_hil.py', '--headless', '--no-panel', '--no-tty-keys',
           '--duration', str(spec['duration']), '--log-csv', str(path.relative_to(ROOT)),
           '--start-mode', spec.get('mode', 'manual')]
    if 'config' in spec:
        cmd += ['--realism', spec['config'], '--realism-scale', str(spec.get('scale', 1))]
    if spec.get('replay'):
        cmd += ['--replay-csv', 'data/real_runs/spinning_target_1796977276076.csv',
                '--replay-source', 'mpc', '--delay-ms', '0', '--replay-log', str(path.relative_to(ROOT)) + '.replay.csv']
    if 'scenario' in spec:
        cmd += ['--scenario', spec['scenario']]
    if 'amp' in spec:
        cmd += ['--scenario-amp', str(spec['amp']), '--scenario-hz', str(spec['hz']),
                '--scenario-start', '6', '--scenario-dur', '10']
    def record(value):
        with LEDGER.open('a') as f:
            f.write(json.dumps(value, ensure_ascii=False) + '\n')
    record(dict(event='start', number=len(starts)+1, command=shlex.join(cmd), **spec))
    print(f"START {len(starts)+1}/24 {name}", flush=True)
    t0 = time.monotonic()
    code = None
    try:
        with (OUT / (name + '.log')).open('w') as log:
            proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            try:
                code = proc.wait(timeout=spec['duration'] * 3 + 45)
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
    finally:
        # Anchored to this repository's invocation; do not touch other users' HIL.
        subprocess.run(['pkill', '-f', '^' + str(PYTHON) + ' sim/run_hil[.]py'], capture_output=True)
        for pid in processes():
            os.kill(pid, signal.SIGTERM)
        residual = processes()
        rows = list(csv.DictReader(path.open())) if path.exists() else []
        result = dict(event='finish', name=name, exit_code=code, wall_s=time.monotonic()-t0,
                      samples=len(rows), final_t=float(rows[-1]['t']) if rows else None, residual=residual)
        record(result)
        print(json.dumps(result), flush=True)
    if code != 0 or residual or not rows:
        raise RuntimeError('Invalid run; inspect log: ' + name)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('matrix', type=Path)
    args = parser.parse_args()
    os.chdir(ROOT)
    for spec in json.loads(args.matrix.read_text()):
        run(spec)


if __name__ == '__main__':
    main()
