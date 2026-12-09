"""Summary of the last line trace in serial_log.txt (env:mission_line, -DLINE_TRACE=1).

    python tools\\line_trace.py                 last trace in tools\\serial_log.txt
    python tools\\line_trace.py -n 2            the 2nd last one (compare runs)
    python tools\\line_trace.py --all           one summary line per trace in the file

Also writes the samples of the chosen trace to tools\\line_trace_last.csv (open it in Excel and
plot pos against cm to see the wobble and the corner).
"""
import argparse
import csv
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SAMPLE = re.compile(r'(\d+),(\d+),(-?\d+),(-?\d+),(\d+)([PBX]?)')
STAMP = re.compile(r'^\[\d+\]\s*')        # "[12] " added by the EEPROM run log


def read_traces(path):
    """Every trace block: (settings lines, stats line, header line, samples)."""
    traces, cur = [], None
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        for raw in f:
            line = STAMP.sub('', raw.strip())
            if line.startswith('LINE SET') and (cur is None or cur['samples'] or cur['header']):
                cur = {'set': [], 'stats': '', 'header': '', 'samples': []}
                traces.append(cur)
            if cur is None:
                continue
            if line.startswith('LINE SET'):
                cur['set'].append(line)
            elif line.startswith('LINE STATS'):
                cur['stats'] = line
            elif line.startswith('LINE TRACE every'):
                cur['header'] = line
            elif line.startswith('LINE TRACE END'):
                cur = None
            elif cur['header']:
                for m in SAMPLE.finditer(line):
                    cm, p10, l, r, black, flag = m.groups()
                    cur['samples'].append({'cm': int(cm), 'pos': int(p10) * 10, 'L': int(l),
                                           'R': int(r), 'black': int(black), 'flag': flag})
    # Serial copy and EEPROM copy of the same run are both in the file: keep one of each run
    out = []
    for t in traces:
        if not t['samples']:
            continue
        if out and out[-1]['stats'] == t['stats'] and out[-1]['set'] == t['set']:
            if len(t['samples']) > len(out[-1]['samples']):
                out[-1] = t
            continue
        out.append(t)
    return out


def setting(t, name):
    m = re.search(r'\b' + name + r' (-?[\d.]+)', ' '.join(t['set']))
    return float(m.group(1)) if m else None


def analyse(t):
    s = t['samples']
    period = 0.05
    m = re.search(r'every (\d+) ms', t['header'])
    if m:
        period = int(m.group(1)) / 1000.0
    max_duty = setting(t, 'max')

    # corners: runs of P samples
    corners, i = [], 0
    while i < len(s):
        if s[i]['flag'] == 'P':
            j = i
            while j < len(s) and s[j]['flag'] == 'P':
                j += 1
            start_cm = s[i]['cm']
            end_cm = s[j]['cm'] if j < len(s) else s[-1]['cm']
            direction = 'right' if s[i]['L'] > s[i]['R'] else 'left'
            # after the pivot (+brake): biggest swing to the far side and where it settled
            k = j
            while k < len(s) and s[k]['flag'] == 'B':
                k += 1
            after = [x for x in s[k:] if x['cm'] <= end_cm + 20 and x['flag'] == '']
            # right pivot = line was on the right (pos < 3500): overshoot = pos > 3500
            over = [x['pos'] - 3500 if direction == 'right' else 3500 - x['pos'] for x in after]
            overshoot = max([0] + over)
            settle = None
            for n in range(len(after) - 2):
                if all(abs(after[n + q]['pos'] - 3500) < 500 for q in range(3)):
                    settle = after[n]['cm'] - end_cm
                    break
            corners.append({'dir': direction, 'at': start_cm, 'pivot_cm': end_cm - start_cm,
                            'pivot_ms': (j - i) * period * 1000, 'overshoot': overshoot,
                            'settle_cm': settle})
            i = j
        else:
            i += 1

    # straights / normal PID: not within 20 cm after a pivot, not the first 30 cm (ramp)
    busy = set()
    for c in corners:
        for x in s:
            if c['at'] - 2 <= x['cm'] <= c['at'] + c['pivot_cm'] + 20:
                busy.add(id(x))
    pid = [x for x in s if x['flag'] == '' and x['cm'] >= 30 and id(x) not in busy]
    errs = [x['pos'] - 3500 for x in pid]
    rms = (sum(e * e for e in errs) / len(errs)) ** 0.5 if errs else 0
    big = [e for e in errs if abs(e) > 300]
    flips = sum(1 for a, b in zip(big, big[1:]) if (a > 0) != (b > 0))
    pid_cm = (pid[-1]['cm'] - pid[0]['cm']) if len(pid) > 1 else 0
    sat = sum(1 for x in s if max_duty is not None and (abs(x['L']) >= max_duty - 0.5 or abs(x['R']) >= max_duty - 0.5))
    lost = sum(1 for x in s if x['flag'] == 'X')
    speeds = [(b['cm'] - a['cm']) / period for a, b in zip(s, s[1:])
              if a['flag'] == '' and b['flag'] == '' and abs(a['pos'] - 3500) < 500 and a['cm'] >= 30]
    return {'corners': corners, 'rms': rms, 'maxerr': max([abs(e) for e in errs] + [0]),
            'flips_per_m': flips / (pid_cm / 100.0) if pid_cm > 0 else 0, 'sat': sat, 'lost': lost,
            'v_straight': sum(speeds) / len(speeds) if speeds else 0, 'n': len(s)}


def short(t, a):
    kp, kd, base = setting(t, 'kp'), setting(t, 'kd'), setting(t, 'base')
    c = '; '.join('%s piv %.1fcm over %d settle %s' % (x['dir'], x['pivot_cm'], x['overshoot'],
                  '%.0fcm' % x['settle_cm'] if x['settle_cm'] is not None else '-') for x in a['corners'])
    res = t['stats'].split(', ')[-1] if t['stats'] else '?'
    return ('base %s kp %s kd %s | rms %4.0f max %4.0f flips/m %.1f | v %.0f cm/s | %s | %s'
            % (base, kp, kd, a['rms'], a['maxerr'], a['flips_per_m'], a['v_straight'], c or 'no pivot', res))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log', nargs='?', default=os.path.join(HERE, 'serial_log.txt'))
    ap.add_argument('-n', type=int, default=1, help='1 = last trace, 2 = the one before, ...')
    ap.add_argument('--all', action='store_true')
    args = ap.parse_args()

    traces = read_traces(args.log)
    if not traces:
        sys.exit('No LINE TRACE found in %s (run tools\\dump_log.ps1 first)' % args.log)
    if args.all:
        for k, t in enumerate(traces, 1):
            print('%2d  %s' % (k, short(t, analyse(t))))
        return
    if args.n > len(traces):
        sys.exit('Only %d traces in the file' % len(traces))
    t = traces[-args.n]
    a = analyse(t)
    for line in t['set']:
        print(line)
    print(t['stats'])
    print()
    print('Samples %d (%s)' % (a['n'], t['header'].split(';')[0]))
    print('Straights/curves (PID only, after 30 cm, not near a corner):')
    print('  error rms %.0f, max %.0f   (pos units, 1000 = one sensor spacing)' % (a['rms'], a['maxerr']))
    print('  side flips per metre %.1f   (error > 300 changing side: high = oscillation)' % a['flips_per_m'])
    print('  speed with the line centred %.0f cm/s' % a['v_straight'])
    print('  samples at the duty limit %d, line lost outside a pivot %d' % (a['sat'], a['lost']))
    for k, c in enumerate(a['corners'], 1):
        print('Corner %d (%s) at %d cm: pivot %.1f cm / ~%.0f ms, overshoot %d, settled after %s'
              % (k, c['dir'], c['at'], c['pivot_cm'], c['pivot_ms'], c['overshoot'],
                 '%.0f cm' % c['settle_cm'] if c['settle_cm'] is not None else 'NOT within 20 cm'))
    if not a['corners']:
        print('No pivot in this trace')

    out = os.path.join(HERE, 'line_trace_last.csv')
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['cm', 'pos', 'error', 'L', 'R', 'black', 'flag'])
        for x in t['samples']:
            w.writerow([x['cm'], x['pos'], x['pos'] - 3500, x['L'], x['R'], x['black'], x['flag']])
    print('\nSamples written to %s' % out)


if __name__ == '__main__':
    main()
