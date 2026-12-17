import csv
import io
import statistics
import subprocess
import sys
from math import isclose
from pathlib import Path


if not __debug__:
    sys.exit("Run without Python optimization so benchmark checks execute.")
if len(sys.argv) != 2:
    sys.exit("Usage: python check_benchmark.py PATH_TO_BENCHMARK")

binary = str(Path(sys.argv[1]).resolve())


def call(args, expected=0):
    command = [binary, *args]
    print(subprocess.list2cmdline(command), flush=True)
    result = subprocess.run(command, capture_output=True, text=True, timeout=30)
    print(f"exit={result.returncode}", flush=True)
    assert result.returncode == expected, result
    if expected:
        assert not result.stdout and result.stderr.startswith("error: ")
    return result.stdout


def rows(output):
    parsed = list(csv.DictReader(io.StringIO(output)))
    assert parsed and all(None not in row and None not in row.values() for row in parsed)
    assert all(row["correctness"] == "exact" for row in parsed)
    return parsed


assert "--order-seed" in call(["--help"])
quick = rows(call(["--quick"]))
assert len(quick) == 6
assert all((row["width"], row["height"], row["samples"], row["depth"]) ==
           ("37", "21", "2", "3") for row in quick)
for row in quick:
    if int(row["requested"]) == 256:
        assert row["effective"] == row["work_units"] and row["clipped"] == "1"

custom_args = ["--scene", "cornell", "--accel", "linear", "--width", "35",
               "--samples", "1", "--depth", "2", "--seed", "18446744073709551615",
               "--threads", "0,1,2,4,256", "--warmups", "1", "--repetitions", "5",
               "--order-seed", "123", "--quick"]
custom = rows(call(custom_args))
reordered = rows(call(["--quick", *custom_args[:-1]]))
ordered = [row for row in custom if row["record"] != "summary"]
assert len(ordered) == 30
assert [int(row["trial_order"]) for row in ordered] == list(range(1, 31))
assert all(row["record"] == "warmup" for row in ordered[:5])
assert [(row["record"], row["requested"], row["round"]) for row in custom] == [
    (row["record"], row["requested"], row["round"]) for row in reordered]
assert all((row["width"], row["height"], row["seed"], row["accel"]) ==
           ("35", "35", "18446744073709551615", "linear") for row in custom)
slots = [[row["requested"] for row in ordered[start:start + 5]]
         for start in range(5, 30, 5)]
assert all(len(set(slot)) == 5 for slot in zip(*slots))
summaries = [row for row in custom if row["record"] == "summary"]
serial = float(next(row["median_seconds"] for row in summaries if row["requested"] == "1"))
for row in summaries:
    times = [float(trial["render_seconds"]) for trial in ordered[5:]
             if trial["requested"] == row["requested"]]
    center = statistics.median(times)
    expected = {"median_seconds": center, "min_seconds": min(times), "max_seconds": max(times),
                "mad_seconds": statistics.median(abs(t - center) for t in times),
                "speedup": serial / center, "efficiency": serial / center / int(row["effective"])}
    for key, value in expected.items():
        assert isclose(float(row[key]), value, rel_tol=1e-8, abs_tol=1e-12), (key, row, value)

one = rows(call(["--quick", "--width", "1", "--threads", "0,8"]))
assert all(row["effective"] == "1" and not row["speedup"] for row in one)
for invalid in (["--unknown"], ["--width"], ["--width", "0"], ["--width", "5x"],
                ["--samples", "-1"], ["--depth", "0"], ["--seed", "-1"],
                ["--seed", "18446744073709551616"], ["--accel", "octree"],
                ["--scene", "invalid"], ["--threads", "-1"], ["--threads", "257"],
                ["--threads", "1,1"], ["--threads", ",1"], ["--threads", "1,,2"],
                ["--threads", "1,"], ["--warmups", "-1"], ["--repetitions", "0"],
                ["--order-seed", "nondeterministic"]):
    call(["--quick", *invalid], expected=1)

for arguments in (["--quick"], ["--quick", "--width", "120", "--repetitions", "20"]):
    with subprocess.Popen([binary, *arguments], stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, text=True) as child:
        child.stdout.close()
        try:
            code = child.wait(timeout=30)
        except subprocess.TimeoutExpired:
            child.kill()
            raise
        diagnostics = child.stderr.read()
    assert code == 1 and "Failed to write benchmark output" in diagnostics, (code, diagnostics)
    print(f"Closed stdout pipe ({' '.join(arguments)}): exit={code}, {diagnostics.strip()}")
