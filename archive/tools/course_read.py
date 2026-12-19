#!/usr/bin/env python3
"""Read the course the car stored in flash straight over USB, no debug session needed.

    python3 tools/course_read.py                      # print it (#COURSE text)
    python3 tools/course_read.py -o tools/course.txt  # also save it
    python3 tools/course_read.py --save dump.bin      # also keep the raw sector
    python3 tools/course_read.py --file dump.bin      # decode a dump saved earlier

Then draw it:  python3 tools/course_map.py tools/course.txt -o map.html

The course lives in the second-to-last 8 KB sector of the 2 MB flash (course_flash.c):
slot 0 (+0) = the plan for try 2, slots 1..7 (+1024 each) = the last 7 try-1 recordings,
each with a run number. "#COURSE RAW" is the newest run (what course_map.py draws), older
runs follow as "#COURSE RUN <number>". Event lines: E <i> <kind> <turn> <exits> <segMs>
<spinMs> (spinMs = how long the spin of that turn took to find the line, 0 = no spin).
Uses LinkServer's flash dump, which halts the program for a moment.
"""
import argparse, os, struct, subprocess, sys, tempfile

LINKSERVER = "/Applications/LinkServer_25.6.131/LinkServer"
DEVICE = "MCXN947:FRDM-MCXN947"
ADDR = 0x200000 - 2 * 0x2000      # second-to-last sector
SLOT, SLOTS = 1024, 8
MAGIC, VERSION, MAX_EVENTS = 0x43525331, 2, 120
HEAD = struct.Struct("<IHHHHHHI")  # magic, version, count, rawCount, deadLeft, seq, reserved, crc
EVENT = struct.Struct("<BBcBHH")   # type, exits, turn, reserved, segMs, spinMs
KIND = {1: "J", 2: "C", 3: "D", 4: "F", 5: "X"}


def crc32(data):
    c = 0xFFFFFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ (0xEDB88320 & -(c & 1))
    return c & 0xFFFFFFFF


def plan_crc(rec):
    """same as plan_crc() in course.c: CRC of what follows crc, xor CRC of what precedes it"""
    size = HEAD.size + EVENT.size * MAX_EVENTS
    return crc32(rec[HEAD.size:size]) ^ crc32(rec[:HEAD.size - 4])


def header(rec):
    """(seq, count) of a valid record, else None"""
    magic, version, count, _, _, seq, _, crc = HEAD.unpack_from(rec)
    if magic != MAGIC or version != VERSION or count > MAX_EVENTS or crc != plan_crc(rec):
        return None
    return seq, count


def decode(name, rec):
    h = header(rec)
    if h is None:
        return [f"#COURSE {name} none"]
    lines = [f"#COURSE {name} {h[1]}"]
    for i in range(h[1]):
        typ, exits, turn, _, seg, spin = EVENT.unpack_from(rec, HEAD.size + i * EVENT.size)
        ex = ("L" if exits & 1 else "-") + ("S" if exits & 2 else "-") + ("R" if exits & 4 else "-")
        lines.append(f"E {i} {KIND.get(typ, '?')} {turn.decode('ascii', 'replace')} {ex} {seg} {spin}")
    return lines


def render(data):
    slots = [data[k * SLOT:(k + 1) * SLOT] for k in range(SLOTS)]
    runs = sorted((header(r)[0], r) for r in slots[1:] if header(r) is not None)
    out = ["#COURSE BEGIN"]
    out += decode("RAW", runs[-1][1]) if runs else ["#COURSE RAW none"]
    out += decode("PLAN", slots[0])
    for seq, rec in reversed(runs):          # newest first, the newest again with its number
        out += decode(f"RUN {seq}", rec)
    out.append("#COURSE END")
    return "\n".join(out) + "\n"


def read_board(path):
    cmd = [LINKSERVER, "flash", DEVICE, "dump", hex(ADDR), hex(SLOTS * SLOT), path]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0 or not os.path.exists(path):
        sys.exit("LinkServer dump failed (probe plugged into J17?):\n" + res.stdout + res.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", help="decode this dump instead of reading the board")
    ap.add_argument("-o", "--out", help="also write the #COURSE text here")
    ap.add_argument("--save", help="also write the raw 8 KB sector here")
    args = ap.parse_args()
    if args.file:
        with open(args.file, "rb") as f:
            data = f.read()
    else:
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "course.bin")
            read_board(p)
            with open(p, "rb") as f:
                data = f.read()
    if len(data) < SLOTS * SLOT:
        sys.exit(f"dump too short: {len(data)} bytes (expected {SLOTS * SLOT})")
    if args.save:
        with open(args.save, "wb") as f:
            f.write(data)
    text = render(data)
    sys.stdout.write(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)


if __name__ == "__main__":
    main()
