#!/usr/bin/env python3
"""The vehicle's flights as a table, from the lab data repository: one row per hand-over.

    usage: flights_table.py <data dir with c*.csv and c*.log> [--tex] [--from c62]

Per hand-over: run, hand-over height, outcome (landed by the deck rule / handed back / stopped),
the camera's last offset in the descent and the height it was decoded at, and the hover's quiet
after hand-over. The deck's state (parked, line, square) is not in the logs: the DECK column is
filled from tools/flights_deck.txt ("c62 parked" per line) and left blank otherwise.
"""
import csv, glob, math, os, re, sys

d = sys.argv[1]; tex = '--tex' in sys.argv
first = int(sys.argv[sys.argv.index('--from') + 1][1:]) if '--from' in sys.argv else 0   # the first run to list
deck = {}
here = os.path.dirname(os.path.abspath(__file__))
if os.path.exists(f'{here}/flights_deck.txt'):
    for line in open(f'{here}/flights_deck.txt'):
        if line.strip() and not line.startswith('#'):
            k, v = line.split(None, 1); deck[k] = v.strip()
rows = []
for log in sorted(glob.glob(f'{d}/c*.log'), key=lambda x: int(re.findall(r'c(\d+)\.log', x)[0])):
    run = re.findall(r'(c\d+)\.log', log)[0]
    if int(run[1:]) < first:
        continue
    text = open(log).read().splitlines()
    csvf = log[:-4] + '.csv'
    data = list(csv.DictReader(open(csvf))) if os.path.exists(csvf) else []
    # split the run into hand-overs by the OFFBOARD lines
    starts = [i for i, l in enumerate(text) if 'OFFBOARD at' in l and 'tracking' in l]
    for n, i in enumerate(starts):
        end = starts[n + 1] if n + 1 < len(starts) else len(text)
        seg = text[i:end]
        h = float(re.findall(r'OFFBOARD at ([0-9.]+)', text[i])[0])
        if any('TOUCHDOWN' in l for l in seg): out = 'landed'
        elif any('handing back' in l for l in seg): out = 'handed back'
        elif any('pilot took over' in l for l in seg): out = 'pilot'
        else: out = 'stopped'
        # the last decode of this hand-over's descent, from the CSV between the hand-over times
        dec = [l for l in seg if l.startswith('[descend]') and 'markers none' not in l and 'e=(' in l]
        last = re.findall(r'e=\(([-+0-9.]+),([-+0-9.]+),([-+0-9.]+)\)', dec[-1])[0] if dec else None
        off = f'{math.hypot(float(last[0]), float(last[1])) * 100:.0f}' if last else ''
        at = f'{float(last[2]):.2f}' if last else ''
        rows.append((run, deck.get(run, ''), f'{h:.2f}', out, off, at))
if tex:
    print(r'\begin{tabular}{llrlrr}'); print(r'\toprule'); print(r'run & deck & hand-over (m) & outcome & last offset (cm) & at (m) \\'); print(r'\midrule')
    for r in rows: print(' & '.join(r) + r' \\')
    print(r'\bottomrule'); print(r'\end{tabular}')
else:
    print('run deck hand-over outcome last_offset_cm at_m')
    for r in rows: print(' '.join(x or '-' for x in r))
n = len(rows); land = sum(1 for r in rows if r[3] == 'landed')
print(f'% {n} hand-overs, {land} landed', file=sys.stderr)
