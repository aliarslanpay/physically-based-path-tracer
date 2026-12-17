import argparse
import csv
import hashlib
import io
import json
import os
import subprocess
import sys
import tempfile
from collections import Counter
from decimal import Decimal
from pathlib import Path
from zipfile import ZipFile


if not __debug__:
    sys.exit("Run without Python optimization so replay checks execute.")

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
POLICIES = ("tile16", "rows", "tile8", "tile32")
SERIES = ("strong", "schedulers", "materials-repeat")
EXE = ".exe" if os.name == "nt" else ""


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def check_source(source, policy, identity):
    manifest = (HERE / "provenance" / f"{policy}-source.sha256").read_text(encoding="utf-8").rstrip("\n")
    assert sha256(manifest.encode()) == identity["source_id"], policy
    for line in manifest.splitlines():
        digest, name = line.split("  ", 1)
        data = (source / name).read_bytes()
        lf = data.replace(b"\r\n", b"\n")
        assert digest in {sha256(data), sha256(lf), sha256(lf.replace(b"\n", b"\r\n"))}, name


def build(scratch, cxx, jobs, identities):
    scratch.mkdir(parents=True)
    archive = subprocess.check_output(["git", "archive", "--format=zip", identities["stage3a"]["revision"]],
                                      cwd=REPO)
    for policy in ("stage3a", *POLICIES):
        source = scratch / policy / "source"
        output = scratch / policy / "build"
        with ZipFile(io.BytesIO(archive)) as baseline:
            baseline.extractall(source)
        patches = [] if policy == "stage3a" else ["stage3b-tracked", "stage3b-benchmark"]
        if policy in ("rows", "tile8", "tile32"):
            patches.append(policy)
        for patch in patches:
            content = (HERE / "patches" / f"{patch}.patch").read_text(encoding="utf-8")
            subprocess.run(["git", "apply", "--whitespace=nowarn", "-"], cwd=source, check=True,
                           input=content.encode(), env={**os.environ, "GIT_CEILING_DIRECTORIES": str(source.parent)})
        check_source(source, policy, identities[policy])
        subprocess.run(["cmake", "-S", source, "-B", output, "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release",
                        f"-DCMAKE_CXX_COMPILER={cxx}", "-DPATHTRACER_WARNINGS_AS_ERRORS=ON"], check=True)
        target = "pathtracer_core" if policy == "stage3a" else "pathtracer_render_scaling"
        subprocess.run(["cmake", "--build", output, "--parallel", str(jobs), "--target", target], check=True)
        thread_flags = [] if os.name == "nt" else ["-pthread"]
        subprocess.run([cxx, "-O3", "-DNDEBUG", "-std=gnu++20", "-Wall", "-Wextra", "-Wpedantic",
                        "-Wconversion", "-Wsign-conversion", "-Wshadow", "-Werror", *thread_flags,
                        "-I", source / "include", HERE / "dump_render.cpp", output / "libpathtracer_core.a",
                        "-o", output / ("dump_render" + EXE)], check=True)


def render(scratch, policy, work, seed, threads, target, height):
    scene, width, spp, depth, accel = work
    exe = scratch / policy / "build" / ("dump_render" + EXE)
    subprocess.run([exe, "--scene", scene, "--width", str(width), "--samples", str(spp), "--depth", str(depth),
                    "--accel", accel, "--seed", str(seed), "--threads", threads, "--output", target],
                   check=True, timeout=600)
    bits, ppm = (target.with_suffix(ext).read_bytes() for ext in (".bits", ".ppm"))
    for data, header, size in ((bits, f"{width} {height}\n", 24), (ppm, f"P6\n{width} {height}\n255\n", 3)):
        assert data.startswith(header.encode()) and len(data) == len(header) + width * height * size, target
    return bits, ppm


def verify(scratch, setup, identities, historical_digests):
    with (HERE / "raw/equivalence.csv").open(newline="", encoding="utf-8") as source:
        comparisons = list(csv.DictReader(source))
    works = setup["workloads"]
    expected = {(work, policy) for work in works for policy in POLICIES}
    with tempfile.TemporaryDirectory(dir=scratch) as temporary:
        directory = Path(temporary)
        references = {}
        for row in comparisons:
            work, policy = row["workload"], row["policy"]
            expected.remove((work, policy))
            identity = identities[policy]
            height, seed = int(row["height"]), setup["render_seed"]
            assert row["source_id"] == identity["source_id"] and row["build_id"] == identity["dump_id"], row
            assert row["requested"] == "16" and row["result"] == "direct match", row
            if work not in references:
                references[work] = render(scratch, "stage3a", works[work], seed, "1", directory / work, height)
            target = directory / f"{work}-{policy}"
            actual = render(scratch, policy, works[work], seed, row["requested"], target, height)
            assert actual == references[work], f"{work}/{policy}: channel bits or PPM differ from serial"
            bits, ppm = map(sha256, actual)
            if historical_digests:
                assert (bits, ppm) == (row["bits_sha256"], row["ppm_sha256"]), f"{work}/{policy}: historical digest mismatch"
            print(f"{work}/{policy} matched serial | bits {bits} | PPM {ppm}")
    assert not expected, expected


def replay(scratch, series, invocation):
    log = (HERE / "raw/invocations.jsonl").read_text(encoding="utf-8").splitlines()
    commands = [json.loads(line) for line in log]
    selected = [cmd for cmd in commands if cmd["series"] == series and invocation in (None, cmd["order"])]
    assert selected, f"No recorded invocation {invocation!r} in {series}"
    with (HERE / "raw" / f"{series}.csv").open(newline="", encoding="utf-8") as source:
        history = list(csv.DictReader(source))
    for cmd in selected:
        exe = scratch / cmd["policy"] / "build" / ("pathtracer_render_scaling" + EXE)
        destination = scratch / f"{series}-{cmd['order']:02}.csv"
        if destination.exists():
            sys.exit(f"Replay output already exists: {destination}")
        result = subprocess.run([exe, *cmd["argv"][1:]], cwd=REPO, check=True, timeout=600,
                                stdout=subprocess.PIPE, text=True)
        actual = list(csv.DictReader(io.StringIO(result.stdout)))
        recorded = [row for row in history if int(row["invocation"]) == cmd["order"]]
        keys = ("record", "scene", "accel", "width", "height", "samples", "depth", "seed", "order_seed",
                "round", "requested", "effective", "clipped", "work_units", "correctness")
        events = [row for row in actual if row["record"] != "summary"]
        assert all(None not in row and None not in row.values() for row in actual), cmd
        assert Counter(tuple(row[k] for k in keys) for row in events) == Counter(
            tuple(row[k] for k in keys) for row in recorded), cmd
        assert Counter(row["requested"] for row in actual if row["record"] == "summary"
                       and row["correctness"] == "exact") == Counter({r["requested"]: 1 for r in recorded}), cmd
        assert len(actual) == len(events) + len({r["requested"] for r in recorded}), cmd
        for position, row in enumerate(events, 1):
            duration = Decimal(row["render_seconds"])
            assert int(row["trial_order"]) == position and duration.is_finite() and duration > 0, row
        with destination.open("x", encoding="utf-8", newline="\n") as output:
            output.write(result.stdout)
        print(destination)


def main():
    parser = argparse.ArgumentParser(description="Rebuild and replay Stage 3 benchmark workloads.")
    parser.add_argument("scratch", type=Path, help="A new build directory for the build command.")
    commands = parser.add_subparsers(dest="action", required=True)
    compile_parser = commands.add_parser("build", help="Build all historical source variants in scratch.")
    compile_parser.add_argument("--cxx", default="c++", help="GCC or Clang driver on PATH or by absolute path.")
    compile_parser.add_argument("--jobs", type=int, default=4)
    verify_parser = commands.add_parser("verify", help="Compare fresh channel bits and PPM bytes.")
    verify_parser.add_argument("--historical-digests", action="store_true", help="Also require the recorded digests.")
    for series in SERIES:
        commands.add_parser(series, help=f"Replay the recorded {series} commands.").add_argument("--invocation", type=int)
    args = parser.parse_args()
    scratch = args.scratch.resolve()
    identities = json.loads((HERE / "provenance/identities.json").read_text(encoding="utf-8"))
    if args.action == "build":
        build(scratch, args.cxx, args.jobs, identities)
    elif args.action == "verify":
        setup = json.loads((HERE / "manifest.json").read_text(encoding="utf-8"))["strong"]
        verify(scratch, setup, identities, args.historical_digests)
    else:
        replay(scratch, args.action, args.invocation)


if __name__ == "__main__":
    main()
