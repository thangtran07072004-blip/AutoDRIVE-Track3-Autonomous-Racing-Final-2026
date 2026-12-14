import sys
import re
import csv
import time
from datetime import datetime
from pathlib import Path

version = sys.argv[1].upper()

root = Path.home()/"autodrive_ws"

stage1 = False
start = None
end = None
passed = False

for line in sys.stdin:

    text = line.rstrip("\n")

    if text.strip()=="INITIAL ACQUISITION STAGE 1":
        stage1 = True

    if text.strip()=="INITIAL ACQUISITION STAGE 2":
        stage1 = False

    # Start only after observed vehicle movement.

    if (
        stage1
        and start is None
        and text.startswith("Phase=")
    ):

        speed = re.search(
            r"Speed=([0-9.]+)",text
        )

        distance = re.search(
            r"Distance=([0-9.]+)",text
        )

        moving = (
            speed is not None
            and float(speed.group(1))>=0.005
        )

        displaced = (
            distance is not None
            and float(distance.group(1))>=0.001
        )

        if moving or displaced:

            start = time.monotonic()

            print(
                "FULL RACE TIMER: STARTED",
                flush=True
            )

    if (
        start is not None
        and end is None
        and text.startswith("FINISH LINE CROSSED | WP=695")
    ):
        end = time.monotonic()

    if "INTEGRATED AUTONOMOUS SYSTEM: PASS" in text:
        passed = True

    if (
        start is not None
        and end is None
        and (
            text.startswith("Phase=")
            or "LAP 1/1" in text
            or "Progress=" in text
        )
    ):

        elapsed = time.monotonic()-start

        text += f" | FullRaceTime={elapsed:.2f} s"

    print(text,flush=True)

elapsed = None

if start is not None:

    if end is None and not passed:
        end = time.monotonic()

    if end is not None:
        elapsed = end-start

status = "PASS" if passed else "DNF"

if passed and elapsed is None:
    status = "PASS - TIMER UNAVAILABLE"

print("\n===== RACE RESULT =====")
print("Version:",version)

if elapsed is not None:
    print(f"Full Race Time: {elapsed:.2f} s")
else:
    print("Full Race Time: N/A")

print("Result:",status)
print("=======================")

history = root/"track3_race_history_wp695_1lap.csv"

new_file = (
    not history.exists()
    or history.stat().st_size==0
)

with history.open("a",newline="") as f:

    writer = csv.writer(f)

    if new_file:

        writer.writerow([
            "timestamp",
            "version",
            "result",
            "full_race_time_s"
        ])

    writer.writerow([
        datetime.now().isoformat(),
        version,
        status,
        round(elapsed,3)
        if elapsed is not None else ""
    ])
