"""Check level-mode parity or run matched rides with the pinned Refloat C controller."""

import csv
import math
import os
import subprocess
import sys
import tarfile
import xml.etree.ElementTree as ET
from itertools import groupby
from pathlib import Path
from tempfile import TemporaryDirectory

PIN = "e96ddab412de8877c79242260a925b3832b95813"
HERE = Path(__file__).resolve().parent


def adjustments(src: Path, work: Path, main: str) -> None:
    # Execute upstream's complete tilt selection, including its signed
    # ATR/brake versus torque-tilt arbitration, after the zero base reference.
    begin = main.index("                torque_tilt_update(")
    end = main.index("d->setpoint = setpoint;", begin) + len("d->setpoint = setpoint;")
    (work / "adjustments.inc").write_text("if (!d->state.darkride) {\n" + main[begin:end] + "\n")
    detector = main.index("static void calculate_setpoint_target(Data *d) {")
    slip_begin = main.index("d->state.mode != MODE_FLYWHEEL &&", detector)
    slip_end = main.index(
        "} else if (d->motor.duty_cycle.value > d->float_conf.tiltback_duty)", slip_begin
    )
    slip_branch = "if (" + main[slip_begin:slip_end].strip() + "}"
    (work / "wheelslip.inc").write_text(
        "if (wheelslip_enabled) {\n" + slip_branch + "\n}\n"
    )
    defaults = []
    for param in ET.parse(src / "conf/settings.xml").getroot().find("Params"):
        if param.tag.startswith(("kp", "ki", "atr", "torquetilt", "torque_tilt.", "braketilt",
                                 "turntilt", "turn_tilt.", "booster_", "brkbooster_")):
            value = param.findtext("valDouble") or param.findtext("valInt")
            if value is None or not math.isfinite(float(value)):
                raise ValueError(param.tag)
            defaults.append(f".{param.tag} = {value},")
    (work / "defaults.inc").write_text("\n".join(defaults) + "\n")
    (work / "host.h").write_text(
        '#include "vesc_c_if.h"\n#undef VESC_IF\nextern vesc_c_if host_api;\n#define VESC_IF (&host_api)\n'
    )


def build(repo: Path, work: Path, *, rolling: bool = False) -> Path:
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
    flags = []
    if rolling:
        adjustments(src, work, main)
        sources += ["lib/utils.c", "atr.c", "torque_tilt.c", "turn_tilt.c", "brake_tilt.c",
                    "time.c", "filters/biquad.c", "filters/sma.c", "filters/smooth_setpoint.c"]
        flags = ["-include", str(work / "host.h")]
    binary = work / "oracle"
    subprocess.run(
        [
            "clang", "-DIS_VESC_LIB", "-O2", "-ffp-contract=off",
            "-Wno-asm-operand-widths", "-Wl,-dead_strip",
            *(f"-I{path}" for path in includes),
            *flags, HERE / ("rolling.c" if rolling else "oracle.c"), *(src / name for name in sources), "-o", binary,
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


def check_rolling(binary: Path, env: dict[str, str]) -> None:
    # A mild ride can stay entirely inside ATR's deadband. Check independently
    # that sustained drive and brake loads actually exercise both modifiers.
    for sign in (1, -1):
        inputs = f"0 0 3000 {30 * sign} 0.25 58\n" * 1000
        output = subprocess.check_output([binary], text=True, input=inputs, env=env)
        rows = output.splitlines()
        if len(rows) != 1000:
            raise ValueError("Incomplete rolling response")
        command, atr, tilt, integral = map(float, rows[-1].split())
        if not all(math.isfinite(v) and sign * v > 0 for v in (command, atr, tilt, integral)):
            raise ValueError(f"Missing signed Refloat response: {rows[-1]}")


def rolling(binary: Path, compare: Path, out: Path) -> None:
    env = os.environ.copy()
    env.pop("KEEL_COMPARE_ZERO_KI", None)
    check_rolling(binary, env)
    out.mkdir(parents=True, exist_ok=True)
    print("controller,road,launch_deg,feature_delta_deg,brake_deg,peak_a,peak_ankle_nm,cruise_deg,cruise_ankle_nm,cruise_integral_a")
    variants = (
        ("Refloat", [binary], env),
        ("ZeroKi", [binary], {**env, "KEEL_COMPARE_ZERO_KI": "1"}),
        ("Keel", [], env),
        ("NoVertical", ["--no-vertical"], env),
    )
    for name, args, environment in variants:
        flat = {}
        for road in ("flat", "rise", "dip", "climb", "axle"):
            stem = out / f"{name}-{road}"
            case = ["axle", "flat"] if road == "axle" else ["body", road]
            with stem.with_suffix(".csv").open("w") as trace:
                run = subprocess.run(
                    [compare.resolve(), "--rolling", *case, *args],
                    stdout=trace, stderr=subprocess.PIPE, text=True, env=environment,
                )
            stem.with_suffix(".log").write_text(run.stderr)
            if run.returncode:
                if road == "axle" and run.returncode == 1 and "stopped: Angle at " in run.stderr:
                    print(f"{name} axle: {run.stderr.strip()}", file=sys.stderr)
                    continue
                raise RuntimeError(f"{stem}: {run.stderr}")
            with stem.with_suffix(".csv").open() as trace:
                rows = list(csv.DictReader(trace))
            # Subtract this controller's own level trajectory at the same ticks.
            pitch = {float(r["time_s"]): float(r["pitch_deg"]) for r in rows}
            if name == "ZeroKi" and any(float(r["integral_a"]) for r in rows):
                raise ValueError("Nonzero integral in diagnostic variant")
            if road == "flat":
                flat = pitch
            if road == "axle":
                print(f"{name} axle completed", file=sys.stderr)
                continue
            if not (float(rows[-1]["distance_m"]) > 9.5 and max(pitch) > 11.5):
                raise ValueError(f"{stem}: incomplete ride")
            launch = max(abs(v) for t, v in pitch.items() if t < 4.5)
            if road == "climb":
                if float(rows[-1]["time_s"]) != 19.998:
                    raise ValueError(f"{stem}: incomplete 20 s climb")
                late = [r for r in rows if float(r["time_s"]) >= 18]
                fields = ("pitch_deg", "ankle_nm", "integral_a")
                cruise = ",".join(f"{sum(float(r[k]) for r in late)/len(late):.4f}" for k in fields)
                feature = ","
            else:
                delta = max(abs(v - flat[t]) for t, v in pitch.items() if 4.5 <= t < 7)
                brake = max(abs(v) for t, v in pitch.items() if 7 <= t < 11.5)
                feature = f"{delta:.4f},{brake:.4f}"
                cruise = ",,"
            current = max(abs(float(r["delivered_a"])) for r in rows)
            effort = max(abs(float(r["ankle_nm"])) for r in rows)
            print(f"{name},{road},{launch:.4f},{feature},{current:.3f},{effort:.3f},{cruise}")


def support(binary: Path, compare: Path) -> None:
    env = os.environ.copy()
    env.pop("KEEL_COMPARE_ZERO_KI", None)
    check_rolling(binary, env)
    result = subprocess.run(
        [compare.resolve(), "--support", str(binary.resolve())],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env,
    )
    if result.returncode:
        raise RuntimeError(result.stderr)
    rows = list(csv.DictReader(result.stdout.splitlines()))
    columns = ("policy", "maneuver", "terrain", "direction", "mass_kg", "holdout")
    rolling_rows = [row for row in rows if row["variant"] == "RefloatRolling"]
    level_rows = [row for row in rows if row["variant"] == "RefloatLevel"]
    rolling_keys = [
        tuple(row[column] for column in columns)
        for row in rolling_rows
    ]
    level_keys = [
        tuple(row[column] for column in columns)
        for row in level_rows
    ]
    if (
        len(rolling_keys) != 48
        or len(set(rolling_keys)) != 48
        or len(level_keys) != 48
        or len(set(level_keys)) != 48
        or set(rolling_keys) != set(level_keys)
    ):
        raise ValueError(
            f"Expected 48 matched RefloatRolling and RefloatLevel cases; "
            f"got {len(rolling_keys)} rows/{len(set(rolling_keys))} unique and "
            f"{len(level_keys)} rows/{len(set(level_keys))} unique"
        )
    sys.stdout.write(result.stdout)


def support_contact(binary: Path, compare: Path, fixture: str | None = None) -> None:
    env = os.environ.copy()
    env.pop("KEEL_COMPARE_ZERO_KI", None)
    env["KEEL_COMPARE_WHEELSLIP"] = "1"
    check_rolling(binary, env)
    command = [compare.resolve(), "--support-contact"]
    if fixture is not None:
        if fixture not in ("55-35", "35"):
            raise ValueError(f"Unknown matched limit fixture: {fixture}")
        command += ["--limit-fixture", fixture]
    command.append(str(binary.resolve()))
    output = subprocess.run(
        command,
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env,
    )
    if output.returncode:
        raise RuntimeError(output.stderr)
    rows = list(csv.DictReader(output.stdout.splitlines()))
    columns = ("policy", "maneuver", "terrain", "direction", "mass_kg", "holdout")
    full = [row for row in rows if row["variant"] == "RefloatRolling"]
    level = [row for row in rows if row["variant"] == "RefloatLevel"]
    def case_keys(group: list[dict[str, str]]) -> list[tuple[str, ...]]:
        return [tuple(row[column] for column in columns) for row in group]

    rolling_keys, level_keys = case_keys(full), case_keys(level)
    if (
        len(rows) != 480
        or
        len(rolling_keys) != 48 or len(set(rolling_keys)) != 48
        or len(level_keys) != 48 or len(set(level_keys)) != 48
        or set(rolling_keys) != set(level_keys)
    ):
        raise ValueError(
            f"Expected 48 matched contact RefloatRolling and RefloatLevel cases; "
            f"got {len(rolling_keys)} and {len(level_keys)}"
        )
    sys.stdout.write(output.stdout)

    probe = {**env, "KEEL_COMPARE_WHEELSLIP_TRACE": "1"}
    ramp = [f"0 0 {2500 + 100 * i} 0 0.5 58\n" for i in range(300)]
    ramp.extend("0 0 32500 0 0 58\n" for _ in range(300))
    result = subprocess.run(
        [binary], input="".join(ramp), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True, env=probe, check=True,
    )
    if len(result.stdout.splitlines()) != len(ramp):
        raise ValueError("Incomplete Refloat wheelslip probe")
    transitions = [
        tuple(int(value.split("=", 1)[1]) for value in line.split())
        for line in result.stderr.splitlines() if line.startswith("wheelslip=")
    ]
    if (
        len(transitions) != 2
        or [state for state, _ in transitions] != [1, 0]
        or transitions[0][1] < 20
        or transitions[1][1] - transitions[0][1] < 100
    ):
        raise ValueError(f"Pinned Refloat wheelslip detector did not trigger and clear: {transitions}")


def support_loads(binary: Path, compare: Path, fixture: str | None = None) -> None:
    env = os.environ.copy()
    env.pop("KEEL_COMPARE_ZERO_KI", None)
    env["KEEL_COMPARE_WHEELSLIP"] = "1"
    check_rolling(binary, env)
    command = [compare.resolve(), "--support-loads"]
    if fixture is not None:
        if fixture not in ("55-35", "35"):
            raise ValueError(f"Unknown matched limit fixture: {fixture}")
        command += ["--limit-fixture", fixture]
    command.append(str(binary.resolve()))
    output = subprocess.run(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
    )
    if output.returncode:
        raise RuntimeError(output.stderr)

    rows = list(csv.DictReader(output.stdout.splitlines()))
    columns = (
        "policy",
        "maneuver",
        "terrain",
        "direction",
        "rider_kg",
        "board_kg",
        "total_kg",
        "holdout",
    )
    case_keys = [tuple(row[column] for column in columns) for row in rows]
    board_masses = {float(row["board_kg"]) for row in rows}
    if len(board_masses) != 1:
        raise ValueError(f"Expected one fixture board mass, got {sorted(board_masses)}")
    board_mass = next(iter(board_masses))
    expected = {
        (
            policy,
            maneuver,
            terrain,
            direction,
            f"{rider:g}",
            f"{board_mass:g}",
            f"{total:g}",
            "true",
        )
        for policy in ("Original", "Reduced")
        for direction in ("1", "-1")
        for maneuver, terrain in (("Accelerate", "Uphill"), ("Brake", "Crest"))
        for rider, total in (
            (97.0 - board_mass, 97.0),
            (97.0, 97.0 + board_mass),
            (113.0, 113.0 + board_mass),
        )
    }
    if len(rows) != 264 or len(set(case_keys)) != 24 or set(case_keys) != expected:
        raise ValueError(
            f"Expected 24 unique heavy-load cases and 264 report rows; "
            f"got {len(set(case_keys))} cases and {len(rows)} rows"
        )
    expected_variants = (
        "Keel",
        "KeelTransient",
        "RefloatLevel",
        "TrailFeel",
        "RefloatRolling",
        "FirmQuick",
        "FirmGradual",
        "LightQuick",
        "LightGradual",
        "SlowRelease",
        "ExtraDamping",
    )
    for variant in expected_variants:
        variant_rows = [row for row in rows if row["variant"] == variant]
        keys = [tuple(row[column] for column in columns) for row in variant_rows]
        if len(keys) != 24 or len(set(keys)) != 24 or set(keys) != expected:
            raise ValueError(f"Expected 24 matched {variant} reference rows, got {len(keys)}")
    sys.stdout.write(output.stdout)


if __name__ == "__main__":
    with TemporaryDirectory() as directory:
        if len(sys.argv) == 5 and sys.argv[1] == "--rolling":
            rolling(build(Path(sys.argv[2]), Path(directory), rolling=True),
                    Path(sys.argv[3]), Path(sys.argv[4]))
        elif len(sys.argv) == 4 and sys.argv[1] == "--effort":
            binary = build(Path(sys.argv[2]), Path(directory), rolling=True)
            env = os.environ.copy()
            env.pop("KEEL_COMPARE_ZERO_KI", None)
            check_rolling(binary, env)
            subprocess.run([Path(sys.argv[3]).resolve(), "--effort", binary], check=True, env=env)
        elif len(sys.argv) == 4 and sys.argv[1] == "--support":
            binary = build(Path(sys.argv[2]), Path(directory), rolling=True)
            support(binary, Path(sys.argv[3]))
        elif len(sys.argv) == 4 and sys.argv[1] == "--support-contact":
            binary = build(Path(sys.argv[2]), Path(directory), rolling=True)
            support_contact(binary, Path(sys.argv[3]))
        elif len(sys.argv) == 5 and sys.argv[1] == "--support-contact-fixture":
            binary = build(Path(sys.argv[2]), Path(directory), rolling=True)
            support_contact(binary, Path(sys.argv[3]), sys.argv[4])
        elif len(sys.argv) == 4 and sys.argv[1] == "--support-loads":
            binary = build(Path(sys.argv[2]), Path(directory), rolling=True)
            support_loads(binary, Path(sys.argv[3]))
        elif len(sys.argv) == 5 and sys.argv[1] == "--support-loads":
            binary = build(Path(sys.argv[2]), Path(directory), rolling=True)
            support_loads(binary, Path(sys.argv[3]), sys.argv[4])
        elif len(sys.argv) == 2 and not sys.argv[1].startswith("--"):
            check(build(Path(sys.argv[1]), Path(directory)))
        else:
            sys.exit("usage: compare --trace | python3 verify.py REFLOAT_REPO\n"
                     "    or python3 verify.py --effort REFLOAT_REPO COMPARE_BINARY\n"
                     "    or python3 verify.py --support REFLOAT_REPO COMPARE_BINARY\n"
                     "    or python3 verify.py --support-contact REFLOAT_REPO COMPARE_BINARY\n"
                     "    or python3 verify.py --support-contact-fixture REFLOAT_REPO COMPARE_BINARY 55-35|35\n"
                     "    or python3 verify.py --support-loads REFLOAT_REPO COMPARE_BINARY [55-35|35]\n"
                     "    or python3 verify.py --rolling REFLOAT_REPO COMPARE_BINARY OUTPUT_DIR")
