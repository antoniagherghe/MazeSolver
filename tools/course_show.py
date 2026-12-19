#!/usr/bin/env python3
"""Show the course the car remembers as soon as it is plugged in (USB-C on J17).

    python3 tools/course_show.py           # read the car now, save, draw, open the map
    python3 tools/course_show.py --wait    # wait until the car is plugged in, then the same
    python3 tools/course_show.py --watch   # keep running: every time the car is plugged in

Each new recording (the flash differs from the last one saved) is kept in tools/runs/ as
<date_time>.txt (course text) and .bin (raw 8 KB flash sector), so the track is remembered
in the repo too. The map always goes to tools/runs/latest.html and opens in the browser.
The car keeps the plan and its last 7 runs in flash, through power-off and re-flashing.
"""
import argparse, datetime, os, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import course_map   # noqa: E402  (tools/ is not a package)
import course_read  # noqa: E402

RUNS = os.path.join(HERE, "runs")
POLL_S = 2.0
PROBE_NAME = "MCU-LINK"


def plugged_in():
    """the MCU-LINK of the FRDM board is on USB (cheap check, no LinkServer)"""
    res = subprocess.run(["/usr/sbin/ioreg", "-p", "IOUSB", "-l", "-w0"], capture_output=True, text=True)
    return PROBE_NAME in res.stdout


def read_sector():
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "course.bin")
        course_read.read_board(path)
        with open(path, "rb") as f:
            return f.read()


def last_saved():
    """bytes of the newest saved sector, or None"""
    if not os.path.isdir(RUNS):
        return None
    bins = sorted(f for f in os.listdir(RUNS) if f.endswith(".bin"))
    if not bins:
        return None
    with open(os.path.join(RUNS, bins[-1]), "rb") as f:
        return f.read()


def show_once():
    data = read_sector()
    text = course_read.render(data)
    os.makedirs(RUNS, exist_ok=True)
    now = datetime.datetime.now()
    stamp = now.strftime("%Y-%m-%d_%H%M%S")
    is_new = data != last_saved()
    if is_new:
        with open(os.path.join(RUNS, stamp + ".bin"), "wb") as f:
            f.write(data)
        with open(os.path.join(RUNS, stamp + ".txt"), "w") as f:
            f.write(text)
    recs = course_map.parse(text)
    note = f"Read from the car {now:%Y-%m-%d %H:%M}" + ("" if is_new else " (same as the last saved run)")
    out = os.path.join(RUNS, "latest.html")
    with open(out, "w", encoding="utf-8") as f:
        f.write(course_map.page(recs, note))
    print(course_map.summary(recs))
    for seq, who, result, secs in course_map.run_rows(recs)[:1]:
        print(f"Newest run: #{seq} {who}, {result}, {secs}")
    print(("saved tools/runs/" + stamp + ".txt" if is_new else "nothing new since the last saved run") + ", map: " + out)
    subprocess.run(["/usr/bin/open", out], check=False)


def wait_for_plug(present):
    """block until the car is plugged in; present = it was already in at the start"""
    while present and plugged_in():          # --watch: wait for unplug first
        time.sleep(POLL_S)
    while not plugged_in():
        time.sleep(POLL_S)
    time.sleep(1.5)                          # let the probe finish enumerating


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--wait", action="store_true", help="wait until the car is plugged in")
    ap.add_argument("--watch", action="store_true", help="show the course every time it is plugged in")
    args = ap.parse_args()
    if args.watch:
        print("Watching for the car on USB (Ctrl-C to stop)...")
        first = True
        while True:
            wait_for_plug(present=not first)
            first = False
            try:
                show_once()
            except SystemExit as e:          # read failed: report, keep watching
                print(e)
    if args.wait and not plugged_in():
        print("Waiting for the car on USB (J17)...")
        wait_for_plug(present=False)
    show_once()


if __name__ == "__main__":
    main()
