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
         8: "LOST", 9: "GAP", 10: "FINISH", 11: "STOP (SW2)", 12: "TIMEOUT (turn found no line)"}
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
