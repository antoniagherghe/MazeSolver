#!/usr/bin/env python3
"""Read the line follower's run log (the "black box", see include/run_log.h).

Plug the board in over USB (J17) and run:
    python3 tools/runlog.py              # read it from the board, print the decisions
    python3 tools/runlog.py --all        # ... and every 10 ms sample
    python3 tools/runlog.py --csv run.csv
    python3 tools/runlog.py --file log.bin   # decode a dump saved earlier

Reading uses LinkServer's flash dump. It halts the program for a moment. The log stays in
flash until the next run ends, so the same run can be read again.
"""
import argparse
import os
import struct
import subprocess
import sys
import tempfile

LINKSERVER = "/Applications/LinkServer_25.6.131/LinkServer"
DEVICE = "MCXN947:FRDM-MCXN947"
LOG_ADDR, LOG_SIZE, HEADER_SIZE = 0x001E0000, 0x00020000, 128
MAGIC, VERSION = 0x474F4C52, 1
NO_POS = 0x7FFF

TYPES = {1: "sample", 2: "GO", 3: "JUNCTION", 4: "DECIDE", 5: "SPIN", 6: "ARMED", 7: "SPIN DONE",
         8: "LOST", 9: "GAP", 10: "FINISH", 11: "STOP (SW2)", 12: "TIMEOUT (turn found no line)",
         13: "raw"}
RAW = 13
SWEEP_PAUSE_MS = 200      # no sensor on for this long = between two sweeps
CHOICES = {1: "LEFT", 2: "STRAIGHT", 3: "RIGHT", 4: "U-TURN"}
WHYS = {1: "LEFT", 2: "RIGHT", 3: "U-TURN", 4: "MISSED LEFT", 5: "MISSED RIGHT",
        6: "EDGE LEFT", 7: "EDGE RIGHT", 8: "DEADEND"}
CFG_NAMES = ["LF_TARGET_POS", "LF_INCH_MS", "LF_BASE_SPEED", "LF_KP*100", "LF_KI*100", "LF_KD*100",
             "LF_SPIN_SPEED", "LF_SPIN_SLOW", "LF_FINISH_MS", "LF_GAP_MS", "LF_LOST_MS",
             "LF_JUNC_CONFIRM", "valid sensors", "LOG_SAMPLE_MS", "LF_INCH_SPEED", "LF_SPIN_STOP_MS"]


def read_board(probe):
    fd, path = tempfile.mkstemp(suffix=".bin")
    os.close(fd)
    cmd = [LINKSERVER, "flash"]
    if probe:
        cmd += ["--probe", probe]
    cmd += [DEVICE, "dump", hex(LOG_ADDR), hex(LOG_SIZE), path]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0 or os.path.getsize(path) < HEADER_SIZE:
        sys.exit("Could not read the board (is the USB cable in J17?):\n" + res.stdout[-800:] + res.stderr[-800:])
    with open(path, "rb") as f:
        data = f.read()
    os.remove(path)
    return data


def parse(data):
    if len(data) < HEADER_SIZE:
        sys.exit("log too short")
    magic, version, rec_size, count, run_ms, dropped, runs = struct.unpack_from("<7I", data, 0)
    if magic != MAGIC:
        sys.exit("No run saved yet (flash is %s). A log is saved when a run ends: finish, SW2, "
                 "or a turn that finds no line." % ("blank" if magic == 0xFFFFFFFF else "not a log"))
    if version != VERSION or rec_size != 8:
        sys.exit("log version %d / record size %d not supported by this reader" % (version, rec_size))
    cfg = struct.unpack_from("<16i", data, 28)
    count = min(count, (len(data) - HEADER_SIZE) // 8)
    recs, t_prev, wrap = [], None, 0
    for i in range(count):
        ms, typ, bits, a, l, r = struct.unpack_from("<HBBhbb", data, HEADER_SIZE + 8 * i)
        if t_prev is not None and ms < t_prev:
            wrap += 65536              # 16-bit time stamps: unwrap
        t_prev = ms
        recs.append((ms + wrap, typ, bits, a, l, r))
    return dict(run_ms=run_ms, dropped=dropped, runs=runs, cfg=cfg, valid=cfg[12] & 0xFF), recs


def bar(bits, valid):
    """left-most sensor first: # black, . white, x not used (dead)"""
    return "".join("x" if not (valid >> i) & 1 else ("#" if (bits >> i) & 1 else ".") for i in range(8))


def describe(rec, valid):
    t, typ, bits, a, l, r = rec
    name = TYPES.get(typ, "?%d" % typ)
    s = bar(bits, valid)
    if typ == 1:
        pos = "  no line" if a == NO_POS else "pos %+5d" % a
        return "  %s  %s  motors L %+4d R %+4d" % (s, pos, l, r)
    if typ == 2:
        return "GO          %s  (target %d)" % (s, a)
    if typ == 3:
        return "JUNCTION    %s" % s
    if typ == 4:
        seen = [n for b, n in ((1, "left"), (2, "straight"), (4, "right")) if a & b] or ["nothing"]
        return "DECIDE      %s  saw %s -> %s" % (s, "+".join(seen), CHOICES.get(l, "?"))
    if typ == 5:
        return "SPIN %-5s  because %s" % ("LEFT" if l < 0 else "RIGHT", WHYS.get(a, "?"))
    if typ == 8:
        return "LOST        last seen %s  pos %+d  left branch recent %d  right branch recent %d" % (s, a, l, r)
    if typ == 9:
        return "GAP         line slid into the dead sensors (last %s, pos %+d)" % (s, a)
    if typ in (6, 7):
        return "%-11s %s" % (name, s)
    return name


def raw_intervals(recs, end_ms):
    """per pin: list of (on, off) times in ms"""
    out, since, prev = [[] for _ in range(8)], [None] * 8, 0
    for t, typ, bits, *_ in recs:
        if typ != RAW:
            continue
        for i in range(8):
            on = (bits >> i) & 1
            if on and since[i] is None:
                since[i] = t
            elif not on and since[i] is not None:
                out[i].append((since[i], t))
                since[i] = None
        prev = t
    for i in range(8):
        if since[i] is not None:
            out[i].append((since[i], max(end_ms, prev)))
    return out


def split_sweeps(iv, working):
    """groups of time where at least one working pin sees the line"""
    spans = sorted((a, b) for i in working for a, b in iv[i])
    sweeps = []
    for a, b in spans:
        if sweeps and a - sweeps[-1][1] < SWEEP_PAUSE_MS:
            sweeps[-1][1] = max(sweeps[-1][1], b)
        else:
            sweeps.append([a, b])
    return sweeps


def centres(iv, working, sweep):
    """time-weighted middle of each pin's black time inside one sweep"""
    c = {}
    for i in working:
        parts = [(max(a, sweep[0]), min(b, sweep[1])) for a, b in iv[i] if b > sweep[0] and a < sweep[1]]
        w = sum(b - a for a, b in parts)
        if w > 0:
            c[i] = sum((a + b) / 2 * (b - a) for a, b in parts) / w
    return c


def best_order(working, sweeps_c):
    """order of the working pins that agrees with the most sweeps, left (first) to right"""
    import itertools
    best, best_score = None, -1
    pairs = {}
    for c in sweeps_c:
        for a in c:
            for b in c:
                if a != b and c[a] < c[b]:
                    pairs[(a, b)] = pairs.get((a, b), 0) + 1
    for perm in itertools.permutations(working):
        score = sum(pairs.get((perm[x], perm[y]), 0)
                    for x in range(len(perm)) for y in range(x + 1, len(perm)))
        if score > best_score:
            best, best_score = perm, score
    total = sum(pairs.values())
    return list(best), (best_score / total if total else 0.0)


def place_slots(order, sweeps_c, n_missing):
    """spread the unused positions: a step between two neighbours that takes about twice
    as long as a normal step hides one position, three times two positions"""
    ratios = []
    for k in range(len(order) - 1):
        r = []
        for c in sweeps_c:
            steps = [c[order[j + 1]] - c[order[j]] for j in range(len(order) - 1)
                     if order[j] in c and order[j + 1] in c]
            if order[k] in c and order[k + 1] in c and steps:
                med = sorted(steps)[len(steps) // 2]
                if med > 0:
                    r.append((c[order[k + 1]] - c[order[k]]) / med)
        ratios.append(sum(r) / len(r) if r else 1.0)
    gaps = [0] * len(ratios)
    for _ in range(n_missing):              # biggest remaining excess first
        k = max(range(len(ratios)), key=lambda j: ratios[j] - 1 - gaps[j], default=None)
        if k is None or ratios[k] - 1 - gaps[k] < 0.5:
            break
        gaps[k] += 1
    slots = [order[0]]
    for k, g in enumerate(gaps):
        slots += [-1] * g + [order[k + 1]]
    return slots, ratios, n_missing - sum(gaps)


def sweep_report(head, recs):
    end = head["run_ms"]
    raw = [r for r in recs if r[1] == RAW]
    print("SENSOR SWEEP, %.1f s, %d changes\n" % (end / 1000, len(raw)))
    iv = raw_intervals(recs, end)
    on_ms = [sum(b - a for a, b in iv[i]) for i in range(8)]
    short = [sum(1 for a, b in iv[i] if b - a < 5) for i in range(8)]
    stuck = [i for i in range(8) if on_ms[i] > 0.9 * end]
    dead = [i for i in range(8) if on_ms[i] == 0]
    working = [i for i in range(8) if i not in stuck and i not in dead]
    for i in range(8):
        state = "ALWAYS BLACK (stuck)" if i in stuck else "NEVER black (dead)" if i in dead else "ok"
        print("  pin %d: black %5.1f%% of the time, %3d blips < 5 ms  %s" % (
            i, 100.0 * on_ms[i] / max(end, 1), short[i], state))
    sweeps = split_sweeps(iv, working)
    sweeps_c = [c for c in (centres(iv, working, s) for s in sweeps) if len(c) >= 3]
    print("\n%d sweeps found (%d crossed 3+ sensors)" % (len(sweeps), len(sweeps_c)))
    if len(working) < 2 or not sweeps_c:
        print("Not enough to work out the order: slide the line under the whole bar, slowly.")
        return
    order, agree = best_order(working, sweeps_c)
    print("Order of the working pins, LEFT to RIGHT: %s  (%.0f%% of pin pairs agree)" % (
        " ".join("S%d" % i for i in order), 100 * agree))
    if agree < 0.8:
        print("  !! sweeps disagree: slide the line always from LEFT to RIGHT, slowly and straight")
    slots, ratios, left_over = place_slots(order, sweeps_c, 8 - len(working))
    print("Time between neighbours (1.0 = normal step, 2.0 = one unused position between):")
    print("  " + "  ".join("S%d-S%d %.1f" % (order[k], order[k + 1], r) for k, r in enumerate(ratios)))
    if left_over:
        print("  %d unused position(s) not found between sensors: assumed at the RIGHT end "
              "(S17 is confirmed left-most); check this" % left_over)
        slots += [-1] * left_over
    slots = slots[:8]
    print("\nPaste into include/Config.h:\n#define SENSOR_MAP            { %s }" %
          ", ".join(str(x) for x in slots))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", help="decode this dump instead of reading the board")
    ap.add_argument("--save", help="also save the raw dump here")
    ap.add_argument("--all", action="store_true", help="print every sample, not only decisions")
    ap.add_argument("--before", type=int, default=300,
                    help="ms of samples to show before each LOST/GAP/SPIN (default 300, 0 = none)")
    ap.add_argument("--csv", help="write every record to this CSV file")
    ap.add_argument("--probe", default="", help="probe serial if more than one is connected")
    args = ap.parse_args()

    if args.file:
        with open(args.file, "rb") as f:
            data = f.read()
    else:
        data = read_board(args.probe)
    if args.save:
        with open(args.save, "wb") as f:
            f.write(data)
    head, recs = parse(data)
    valid = head["valid"]
    if any(r[1] == RAW for r in recs):
        sweep_report(head, recs)
        return

    print("Run %d since power-on, %.1f s, %d records%s" % (
        head["runs"], head["run_ms"] / 1000, len(recs),
        ", first %d dropped (buffer full)" % head["dropped"] if head["dropped"] else ""))
    print("Settings: " + ", ".join("%s=%s" % (n, (bar(v, 0xFF) if n == "valid sensors" else v))
                                   for n, v in zip(CFG_NAMES, head["cfg"])))
    print("Sensor bar, left-most first: # black  . white  x dead\n")

    if args.csv:
        with open(args.csv, "w") as f:
            f.write("t_ms,type,sensors,a,l,r\n")
            for t, typ, bits, a, l, r in recs:
                f.write("%d,%s,%s,%d,%d,%d\n" % (t, TYPES.get(typ, typ), bar(bits, valid), a, l, r))
        print("wrote %s\n" % args.csv)

    shown = set()
    if not args.all and args.before > 0:
        times = [r[0] for r in recs if r[1] in (5, 8, 9, 12)]
        for i, rec in enumerate(recs):
            if rec[1] == 1 and any(0 <= t - rec[0] <= args.before for t in times):
                shown.add(i)
    for i, rec in enumerate(recs):
        if rec[1] == 1 and not args.all and i not in shown:
            continue
        print("%8.3f  %s" % (rec[0] / 1000, describe(rec, valid)))


if __name__ == "__main__":
    main()
