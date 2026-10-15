#!/usr/bin/env python3
"""Run the PTY simulator without touching hardware or killing other sessions."""
import argparse
import csv
from pathlib import Path
import re
import subprocess
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--zone', type=int, choices=[1, 2], default=1)
    parser.add_argument('--time', type=float, default=180)
    parser.add_argument('--block', action='append', default=[])
    parser.add_argument('--expect-hold', action='store_true')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    source = root / 'pi4' / 'Path Planning'
    output = root / '.local' / 'smoke' / ('z%d-%d' % (args.zone, time.time_ns()))
    output.mkdir(parents=True)
    truth, pty = output / 'truth.csv', output / 'pty.txt'
    pose = '0.14,2.40,1.5708' if args.zone == 1 else '0.14,0.28,1.5708'
    blocks = [value for block in args.block for value in ['--block', block]]
    with (output / 'sim.log').open('w') as sim_log:
        sim = subprocess.Popen([str(source / 'build/sim_f407'), '--pose', pose,
                                '--truth-file', str(truth), '--pty-file', str(pty),
                                '--duration', str(args.time + 10)], cwd=source,
                               stdout=sim_log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 5
            while not pty.exists() and time.monotonic() < deadline:
                if sim.poll() is not None:
                    raise RuntimeError('Simulator exited before opening PTY')
                time.sleep(0.02)
            device = pty.read_text().strip()
            print('Running zone %d; output=%s' % (args.zone, output), flush=True)
            with (output / 'main.log').open('w') as main_log:
                result = subprocess.run([str(source / 'build/vision_main'), '--device', device,
                                         '--mode', 'plan', '--zone', str(args.zone),
                                         '--time', str(args.time), '--truth', str(truth),
                                         '--telemetry', str(output / 'telemetry.ndjson')] + blocks,
                                        cwd=source, stdout=main_log, stderr=subprocess.STDOUT,
                                        timeout=args.time + 15)
            if result.returncode:
                raise RuntimeError('vision_main exited with %d' % result.returncode)
        finally:
            sim.terminate()
            try:
                sim.wait(timeout=5)
            except subprocess.TimeoutExpired:
                sim.kill()
                sim.wait()
    text = (output / 'main.log').read_text()
    print('\n'.join(text.splitlines()[-7:]))
    if args.expect_hold:
        if 'astar_fail' not in (output / 'telemetry.ndjson').read_text() or '全部完成' in text:
            raise RuntimeError('Expected unreachable route was not held')
        with truth.open() as file:
            rows = list(csv.DictReader(file))
        end = float(rows[-1]['t_us'])
        tail = [row for row in rows if float(row['t_us']) > end - 2e6]
        for key in ['x', 'y']:
            values = [float(row[key]) for row in tail]
            if max(values) - min(values) > 0.0005:
                raise RuntimeError('Hold position moved by more than 0.5 mm')
        print('PASS: unreachable route held position within 0.5 mm during final 2 seconds')
    elif not re.search(r'到达 (\d+)/\1 航点（全部完成）', text):
        raise RuntimeError('Mission did not complete before timeout')
    sweep = subprocess.run(['python3', str(source / 'tools/sweep_check.py'), str(truth),
                            str(source / 'config/map_field.yaml'), '--png', str(output / 'sweep.png')] + blocks,
                           cwd=source, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    (output / 'sweep.log').write_text(sweep.stdout)
    print(sweep.stdout)
    if sweep.returncode:
        raise RuntimeError('Sweep validation failed; inspect sweep.log')
    print('PASS: smoke simulation; this does not validate physical hardware')


if __name__ == '__main__':
    main()
