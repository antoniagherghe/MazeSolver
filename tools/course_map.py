#!/usr/bin/env python3
"""Draw the course the explorer (SW2) recorded, the speedster route and the stored runs.

The car prints its stored course at start-up when a debugger is connected:
    #COURSE BEGIN
    #COURSE RAW <n>        then n lines: E <idx> <J|C|D|F|X> <turn L/S/R/B> <exits LSR> <segMs>
    #COURSE PLAN <n>       same format (the speedster route, dead ends removed)
    #COURSE END
Copy the IDE Console text into a file and run:
    python3 tools/course_map.py console.txt -o course_map.html

Distances come from the driving time between events at constant speed, so the map is to
scale only roughly. The car starts at the bottom, facing up.
"""
import argparse, html, math, re, sys

TURN = {'L': -90, 'S': 0, 'R': 90, 'B': 180}
KIND = {'J': 'junction', 'C': 'corner', 'D': 'dead end', 'F': 'finish', 'X': 'stopped'}

def parse(text):
    recs, cur = {}, None
    for line in text.splitlines():
        line = line.strip()
        m = re.match(r'#COURSE RUN (\d+) (\d+) (explorer|speedster|aggressive|aggressiver) (\d+)', line)
        if m:                           # a stored run: listed with its time, not drawn
            cur = ('RUN', int(m.group(1)))
            recs.setdefault('RUNS', []).append(dict(seq=int(m.group(1)), who=m.group(3),
                                                    ms=int(m.group(4)), ev=[]))
            recs[cur] = recs['RUNS'][-1]['ev']
            continue
        if line.startswith('#COURSE') and not re.match(r'#COURSE (RAW|PLAN) ', line):
            cur = None                  # BEGIN / END / runs from older tools: not drawn
            continue
        m = re.match(r'#COURSE (RAW|PLAN) (\S+)', line)
        if m:
            cur = m.group(1); recs[cur] = [] if m.group(2) != 'none' else None
            if recs[cur] is None: cur = None
            continue
        m = re.match(r'E (\d+) ([JCDFX]) ([LSRB]) ([L-])([S-])([R-]) (\d+)(?: (\d+))?', line)
        if m and cur:
            recs[cur].append(dict(i=int(m.group(1)), t=m.group(2), turn=m.group(3),
                                  ex={k for k in (m.group(4), m.group(5), m.group(6)) if k != '-'},
                                  ms=int(m.group(7)), spin=int(m.group(8)) if m.group(8) else None))
    return recs

def _heading(x0, y0, x1, y1):
    """heading (0 = up, clockwise degrees, rounded to 90) of the move from (x0,y0) to (x1,y1)"""
    h = math.degrees(math.atan2(x1 - x0, -(y1 - y0)))
    return int(round(h / 90.0)) * 90 % 360


def walk(events, ms_per_unit=10.0):
    """path points and annotated nodes; heading 0 = up, clockwise degrees.
    Distances come from driving time, which is not exact. After a dead end the car drives
    back the way it came, so the events that follow are put back on the nodes it passed on
    the way in (a corner in the branch, then the junction it left from): a junction visited
    twice is drawn once, where it really is."""
    x = y = 0.0; h = 0
    pts = [(x, y)]; nodes = []
    stack = []                      # nodes on the way in, for retracing after a dead end
    returning = False
    for e in events:
        if returning and stack and e['t'] in 'JC':
            p = stack[-1]
            h = _heading(x, y, p['x'], p['y']) if (x, y) != (p['x'], p['y']) else (h + 180) % 360
            x, y = p['x'], p['y']
            nodes.append(dict(e, x=x, y=y, h=h, back=True))
            pts.append((x, y))
            h = (h + TURN[e['turn']]) % 360
            if e['t'] == 'C':
                stack.pop()         # a corner inside the dead-end branch, retraced
            else:
                returning = False   # back at the junction: the next part is new
            continue
        d = max(e['ms'], 1) / ms_per_unit
        x += d * math.sin(math.radians(h)); y -= d * math.cos(math.radians(h))
        pts.append((x, y))
        nodes.append(dict(e, x=x, y=y, h=h, back=False))
        if e['t'] == 'D':
            returning = True
            h = (h + 180) % 360
        elif e['t'] in 'JC':
            stack.append(nodes[-1])
            h = (h + TURN[e['turn']]) % 360
        else:
            returning = False
    return pts, nodes


TURN_WORD = {'L': 'left', 'S': 'straight', 'R': 'right', 'B': 'back'}


def newest_speedster(recs):
    runs = [r for r in recs.get('RUNS') or [] if r['who'] != 'explorer' and r['ev']]
    return max(runs, key=lambda r: r['seq']) if runs else None


def svg(recs):
    raw, plan = recs.get('RAW'), recs.get('PLAN')
    if not raw:
        return '<p>No explorer run stored on the car (run the explorer, SW2, first).</p>'
    rpts, rnodes = walk(raw)
    ppts, pnodes = walk(plan) if plan else ([], [])
    spd = newest_speedster(recs)
    spts, snodes = walk(spd['ev']) if spd else ([], [])
    allp = rpts + ppts + spts
    minx = min(p[0] for p in allp) - 80; maxx = max(p[0] for p in allp) + 130
    miny = min(p[1] for p in allp) - 60; maxy = max(p[1] for p in allp) + 60
    w, hgt = maxx - minx, maxy - miny
    out = [f'<svg viewBox="{minx:.0f} {miny:.0f} {w:.0f} {hgt:.0f}" width="100%" style="max-height:80vh;background:#fafafa;border:1px solid #ddd;border-radius:8px">']
    poly = lambda pts: ' '.join(f'{x:.1f},{y:.1f}' for x, y in pts)
    # branches the explorer saw but never drove (stubs)
    for n in rnodes:
        if n['t'] != 'J' or n['back']: continue
        for ex in n['ex']:
            if ex == n['turn']: continue
            a = math.radians(n['h'] + TURN[ex])
            out.append(f'<line x1="{n["x"]:.1f}" y1="{n["y"]:.1f}" x2="{n["x"]+30*math.sin(a):.1f}" y2="{n["y"]-30*math.cos(a):.1f}" stroke="#bbb" stroke-width="5" stroke-dasharray="6 5" stroke-linecap="round"/>')
    out.append(f'<polyline points="{poly(rpts)}" fill="none" stroke="#222" stroke-width="7" stroke-linejoin="round" stroke-linecap="round" opacity="0.25"/>')
    if spts:
        out.append(f'<polyline points="{poly(spts)}" fill="none" stroke="#8250df" stroke-width="3" stroke-dasharray="8 6" stroke-linejoin="round" stroke-linecap="round"/>')
    if ppts:
        out.append(f'<polyline points="{poly(ppts)}" fill="none" stroke="#1a7f37" stroke-width="4" stroke-linejoin="round" stroke-linecap="round"/>')
    out.append(f'<circle cx="0" cy="0" r="9" fill="#0969da"/><text x="14" y="5" font-size="14" fill="#0969da">START</text>')
    for n in rnodes:                                   # dead ends the explorer found
        if n['t'] == 'D':
            out.append(f'<circle cx="{n["x"]:.1f}" cy="{n["y"]:.1f}" r="6" fill="#cf222e"/>'
                       f'<text x="{n["x"]+9:.1f}" y="{n["y"]+4:.1f}" font-size="11" fill="#cf222e">dead end</text>')
    for k, n in enumerate(pnodes):                     # the route, numbered as the speedster drives it
        if n['t'] == 'F':
            out.append(f'<rect x="{n["x"]-16:.1f}" y="{n["y"]-16:.1f}" width="32" height="32" fill="#111"/><text x="{n["x"]+22:.1f}" y="{n["y"]+5:.1f}" font-size="14" fill="#1a7f37">FINISH</text>')
            continue
        col = '#bf8700' if n['t'] == 'J' else '#6e7781'
        out.append(f'<circle cx="{n["x"]:.1f}" cy="{n["y"]:.1f}" r="7" fill="{col}"/>'
                   f'<text x="{n["x"]+10:.1f}" y="{n["y"]-8:.1f}" font-size="13" font-weight="600" fill="#1a7f37">{k} {TURN_WORD[n["turn"]]}</text>')
    out.append('</svg>')
    return '\n'.join(out)

def table(recs):
    rows = []
    spd = newest_speedster(recs)
    sets = [('Speedster route (the steps on the map)', recs.get('PLAN')),
            (f'Newest route run (#{spd["seq"]}, {spd["who"]})' if spd else '', spd['ev'] if spd else None),
            ('Explorer recording', recs.get('RAW'))]
    for title, ev in sets:
        if not ev: continue
        rows.append(f'<h3>{title}</h3><table><tr><th>#</th><th>what</th><th>turn</th><th>exits seen</th><th>driving time before</th><th>spin</th></tr>')
        for e in ev:
            spin = f'{e["spin"]} ms' if e.get('spin') else ''
            rows.append(f'<tr><td>{e["i"]}</td><td>{KIND[e["t"]]}</td><td>{e["turn"] if e["t"] in "JCD" else ""}</td><td>{"".join(sorted(e["ex"], key="LSR".index))}</td><td>{e["ms"]} ms</td><td>{spin}</td></tr>')
        rows.append('</table>')
    return '\n'.join(rows)

def summary(recs):
    """one line: what the explorer found"""
    raw, plan = recs.get('RAW') or [], recs.get('PLAN') or []
    count = lambda t: sum(1 for e in raw if e['t'] == t)
    end = {'F': 'reached the finish', 'X': 'stopped before the finish'}.get(raw[-1]['t'], '') if raw else ''
    if not raw:
        return 'No explorer run stored on the car.'
    secs = sum(e['ms'] for e in raw) / 1000
    return (f'Explorer: {len(raw)} events, {count("J")} junctions, {count("C")} corners, {count("D")} dead ends, '
            f'{end}, {secs:.1f} s of driving. Route for the speedster: {len(plan)} events.')


def run_rows(recs):
    """(run, who, result, time) for every stored run, newest first"""
    rows = []
    for r in recs.get('RUNS') or []:
        ev = r['ev']
        result = {'F': 'finish', 'X': 'stopped'}.get(ev[-1]['t'], '?') if ev else '?'
        secs = (f'{r["ms"] / 1000:.2f} s' if r['ms'] else
                f'~{sum(e["ms"] for e in ev) / 1000:.1f} s driving (no run time stored)')
        rows.append((r['seq'], r['who'], result, secs))
    return rows


def runs_table(recs):
    rows = run_rows(recs)
    if not rows:
        return ''
    out = ['<h3>Runs stored on the car (newest first)</h3><table><tr><th>run</th><th>who</th><th>result</th><th>time</th></tr>']
    for seq, who, result, secs in rows:
        style = ' style="color:#8250df;font-weight:600"' if who != 'explorer' else ''
        out.append(f'<tr><td>{seq}</td><td{style}>{who}</td><td>{result}</td><td>{secs}</td></tr>')
    out.append('</table>')
    return '\n'.join(out)


def page(recs, subtitle=''):
    """the whole HTML page for parsed records"""
    sub = f'<p style="color:#57606a">{html.escape(subtitle)}</p>' if subtitle else ''
    return f'''<!DOCTYPE html><html><head><meta charset="utf-8"><title>Course map</title>
<style>body{{font-family:system-ui,sans-serif;margin:24px;color:#1f2328}} table{{border-collapse:collapse;margin-bottom:16px}}
td,th{{border:1px solid #d0d7de;padding:4px 10px;text-align:left}} .k span{{display:inline-block;margin-right:18px}}</style></head><body>
<h2>Course map (recorded by the explorer)</h2>
{sub}<p><b>{html.escape(summary(recs))}</b></p>
<p class="k"><span>&#9679; <b style="color:#0969da">start</b></span><span><b style="color:#bf8700">&#9679; junction</b></span>
<span><b style="color:#6e7781">&#9679; corner</b></span><span><b style="color:#cf222e">&#9679; dead end</b></span>
<span><b style="color:#1a7f37">green = speedster route, numbered by step</b></span><span style="color:#8250df">purple dashed = newest route run (speedster / aggressive / aggressiver)</span><span style="color:#999">grey = explorer, dashed stub = branch not taken</span></p>
{svg(recs)}
{runs_table(recs)}
{table(recs)}
</body></html>'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('console'); ap.add_argument('-o', '--out', default='course_map.html')
    a = ap.parse_args()
    recs = parse(open(a.console, encoding='utf-8', errors='replace').read())
    open(a.out, 'w', encoding='utf-8').write(page(recs))
    print('wrote', a.out)

if __name__ == '__main__':
    main()
