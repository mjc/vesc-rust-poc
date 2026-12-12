"""Replay compare --trace through the pinned upstream level control loop."""

import csv
import math
import subprocess
import sys
import tarfile
from itertools import groupby
from pathlib import Path
from tempfile import TemporaryDirectory

PIN = "e96ddab412de8877c79242260a925b3832b95813"
HERE = Path(__file__).resolve().parent


def build(repo: Path, work: Path) -> Path:
    # Never build from the caller's working tree, which may have local edits.
    archive = work / "sources.tar"
    subprocess.run(
        ["git", "-C", repo, "archive", "-o", archive, PIN, "src", "vesc_pkg_lib"],
        check=True,
    )
    with tarfile.open(archive) as files:
        files.extractall(work, filter="data")
    src = work / "src"
    sdk = work / "vesc_pkg_lib"
    st = sdk / "stdperiph_stm32f4"
    # Compile the static function itself without the unrelated firmware entry
    # points in main.c. The pinned source has a closing brace at column zero.
    main = (src / "main.c").read_text()
    begin = main.index("static void pid_control(Data *d, float dt) {")
    end = main.index("\n}\n", begin) + 3
    (work / "pid_control.inc").write_text(main[begin:end])
    includes = [work, src, sdk, st / "CMSIS/ST", st / "CMSIS/include", st / "inc"]
    sources = ["pid.c", "filters/ema.c", "motor_data.c", "booster.c", "motor_control.c"]
    binary = work / "oracle"
    subprocess.run(
        [
            "clang", "-DIS_VESC_LIB", "-O2", "-ffp-contract=off",
            "-Wno-asm-operand-widths", "-Wl,-dead_strip",
            *(f"-I{path}" for path in includes),
            HERE / "oracle.c", *(src / name for name in sources), "-o", binary,
        ],
        check=True,
    )
    return binary


def replay(binary: Path, inputs: str) -> list[float]:
    output = subprocess.check_output([binary], text=True, input=inputs)
    return [float(line) for line in output.splitlines()]


def check(binary: Path) -> None:
    golden = (HERE / "currents.txt").read_text().splitlines()
    measured = replay(binary, (HERE / "inputs.txt").read_text())
    for expected, actual in zip(golden, measured, strict=True):
        if not math.isclose(float(expected), actual, abs_tol=1e-5):
            raise ValueError(f"C vector changed from {expected} to {actual}")
    # Normal runs do not necessarily reach the integral ceiling.
    plateau = replay(binary, "0.2 0 0 0.002\n" * 500 + "0 0 0 0.002\n" * 100)
    if not math.isclose(plateau[-1], 30 * 0.6075 / 0.62775, abs_tol=1e-5):
        raise ValueError("Unexpected C integral limit")

    peak = 0.0
    updates = 0
    seen = set()
    columns = ("maneuver", "mass_kg", "direction", "imu_ms", "rider_ms", "rider_rate_gain_s")
    trace = (row for row in csv.DictReader(sys.stdin) if row["controller"] == "Refloat")
    for key, chunk in groupby(trace, lambda r: tuple(r[c] for c in columns)):
        if key in seen:
            raise ValueError(f"Duplicate history {key}")
        seen.add(key)
        rows = list(chunk)
        delay = int(rows[0]["imu_ms"]) // 2
        start = max(delay, 2)
        if len(rows) <= start:
            raise ValueError(f"Missing controller inputs for {key}")
        inputs = []
        for i, row in enumerate(rows):
            if int(row["time_ms"]) != 2 * i:
                raise ValueError(f"Missing tick {i} for {key}")
            if i < start:
                if float(row["requested_a"]) != 0:
                    raise ValueError(f"Command before measurements for {key}")
                continue
            imu, motor = rows[i - delay], rows[i - 2]
            speed = float(motor["speed_mps"]) / 0.1325 - float(motor["deck_rad_s"])
            erpm = speed * 15 * 60 / math.tau
            inputs.append(f"{imu['deck_rad']} {imu['deck_rad_s']} {erpm} 0.002\n")
        # New process per board, with no integrator or filter history shared.
        currents = replay(binary, "".join(inputs))
        for row, current in zip(rows[start:], currents, strict=True):
            diff = abs(float(row["requested_a"]) - current)
            if not math.isfinite(diff) or diff > 1e-5:
                raise ValueError(f"{key} at {row['time_ms']} ms differs by {diff} A")
            peak = max(peak, diff)
            updates += 1
    if len(seen) != 1152:
        raise ValueError(f"Expected 1152 histories, got {len(seen)}")
    print(f"{PIN}  {len(seen)} histories, {updates} updates, max error {peak:.3g} A")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: compare --trace | python3 verify.py PATH_TO_REFLOAT_REPO")
    with TemporaryDirectory() as directory:
        check(build(Path(sys.argv[1]), Path(directory)))
