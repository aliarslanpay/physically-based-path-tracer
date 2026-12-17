import argparse
import csv
import json
import random
import sys
from collections import Counter, defaultdict
from decimal import Decimal
from pathlib import Path
from statistics import geometric_mean, median


if not __debug__:
    sys.exit("Run without Python optimization so record checks execute.")

HERE = Path(__file__).resolve().parent
LABELS = {"materials": "Materials", "cornell": "Cornell", "mesh": "Procedural mesh",
          "tile16": "16 × 16", "tile8": "8 × 8", "tile32": "32 × 32", "rows": "Rows"}
SERIES_LABELS = {"strong": "Strong scaling", "schedulers": "Scheduler screen",
                 "materials-repeat": "Focused Materials repeat"}


def rotated(values, offset):
    offset %= len(values)
    return values[offset:] + values[:offset]


def load_series(name, setup, identities, commands):
    with (HERE / "raw" / f"{name}.csv").open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    counts = setup["workers"].split(",")
    invocations = defaultdict(list)
    measured = 0
    for event, row in enumerate(rows, 1):
        assert row["series"] == name and row["correctness"] == "exact", row
        assert int(row["event_order"]) == event, row
        assert row["record"] in ("trial", "warmup"), row
        if row["record"] == "trial":
            measured += 1
        assert row["measured_order"] == (str(measured) if row["record"] == "trial" else ""), row
        invocations[int(row["invocation"])].append(row)

    rng = random.Random(setup["ordering_seed"])
    names = list(setup["workloads"])
    rng.shuffle(names)
    orders = {work: rng.sample(setup["policies"], len(setup["policies"])) for work in names}
    expected = [(i + 1, work, policy) for i in range(setup["blocks"])
                for work in rotated(names, i) for policy in rotated(orders[work], i)]
    cells = defaultdict(dict)
    contexts = {}
    round_orders = {}
    assert list(invocations) == list(range(1, len(expected) + 1)), name
    assert len(commands) == len(expected), name
    for (number, trials), cmd, planned in zip(invocations.items(), commands, expected, strict=True):
        first = trials[0]
        block, work, policy = int(first["block"]), first["workload"], first["policy"]
        assert (block, work, policy) == planned, first
        source = identities[policy]
        scene, width, spp, depth, accel = setup["workloads"][work]
        height = int(first["height"])
        assert contexts.setdefault(work, (width, height, spp, depth)) == (width, height, spp, depth)
        order = [row["requested"] for row in trials[:len(counts)]]
        assert sorted(order) == sorted(counts), first
        assert round_orders.setdefault((block, work), order) == order, first
        order_seed = setup["ordering_seed"] + (block - 1) * len(names) + names.index(work)
        assert int(first["order_seed"]) == order_seed, first
        warmups, repeats = setup["warmups_per_invocation"], setup["measured_per_invocation"]
        assert len(trials) == len(counts) * (warmups + repeats), first
        assert (cmd["order"], cmd["policy"], cmd["status"]) == (number, policy, 0), cmd
        argv = [source["build_dir"] + "/pathtracer_render_scaling.exe", "--scene", scene,
                "--width", str(width), "--samples", str(spp), "--depth", str(depth),
                "--seed", str(setup["render_seed"]), "--accel", accel, "--threads", setup["workers"],
                "--warmups", str(warmups), "--repetitions", str(repeats),
                "--order-seed", first["order_seed"]]
        assert cmd["argv"] == argv, cmd
        edge = int(policy[4:]) if policy.startswith("tile") else 0
        units = ((width + edge - 1) // edge) * ((height + edge - 1) // edge) if edge else height
        for i, row in enumerate(trials):
            round_index, slot = divmod(i, len(counts))
            request = int(order[(slot + round_index) % len(counts)])
            effective = min(request, units)
            context = dict(block=block, workload=work, policy=policy, scene=scene, accel=accel,
                           width=width, height=height, samples=spp, depth=depth, trial_order=i + 1,
                           seed=setup["render_seed"], order_seed=first["order_seed"], work_units=units,
                           requested=request, effective=effective, clipped=int(request != effective),
                           source_revision=source["revision"], source_id=source["source_id"],
                           build_id=source["build_id"], record="warmup" if round_index < warmups else "trial",
                           round=round_index + 1 if round_index < warmups else round_index - warmups + 1)
            assert all(row[k] == str(v) for k, v in context.items()), row
            time = Decimal(row["render_seconds"])
            assert time.is_finite() and time > 0, row
            if row["record"] == "trial":
                cells[work, policy, request, effective][block, int(row["round"])] = (time, number)
    assert all(len(trials) == setup["blocks"] * repeats for trials in cells.values()), name
    return contexts, cells


def table(headers, rows):
    for row in (headers, ["---"] * len(headers), *rows):
        print("| " + " | ".join(map(str, row)) + " |")


def detailed(name, cells, centers, effective):
    print(f"\n## {SERIES_LABELS[name]}\n")
    rows = []
    for (work, policy, count, actual), trials in sorted(cells.items()):
        times = [value for value, _ in trials.values()]
        center = centers[work, policy, count]
        speed = centers[work, policy, 1] / center if (work, policy, 1) in centers else None
        mad = median(abs(time - center) for time in times)
        rows.append((LABELS[work], LABELS[policy], count, actual, len(times), f"{center * 1000:.1f}",
                     f"{min(times) * 1000:.3f}", f"{max(times) * 1000:.3f}", f"{mad * 1000:.3f}",
                     f"{speed:.2f}×" if speed else "—", f"{100 * speed / actual:.1f}%" if speed else "—"))
    table(["Workload", "Policy", "Requested", "Effective", "n", "Median ms", "Min ms", "Max ms",
           "MAD ms", "Speedup", "Efficiency"], rows)

    print("\n### Matched trials against 16 × 16\n")
    rows = []
    for (work, policy, count, _), trials in sorted(cells.items()):
        if policy == "tile16":
            continue
        base = cells[work, "tile16", count, effective[work, "tile16", count]]
        assert trials.keys() == base.keys(), (work, policy, count)
        deltas = [100 * (time / base[key][0] - 1) for key, (time, _) in trials.items()]
        gaps = Counter(abs(invocation - base[key][1]) for key, (_, invocation) in trials.items())
        delta = 100 * (centers[work, policy, count] / centers[work, "tile16", count] - 1)
        rows.append((LABELS[work], LABELS[policy], count, f"{delta:+.2f}%", f"{median(deltas):+.2f}%",
                     f"{min(deltas):+.2f}% to {max(deltas):+.2f}%",
                     f"{sum(value < 0 for value in deltas)}/{len(deltas)}", f"{gaps[1]}/{len(deltas)}"))
    table(["Workload", "Candidate", "Requested", "Change of medians", "Median paired change",
           "Paired range", "Candidate faster", "Adjacent invocations"], rows)


def production(contexts, centers, effective):
    counts = (1, 2, 4, 8, 16)
    rows = []
    for work, (width, height, spp, depth) in contexts.items():
        one, two, four, eight, sixteen = (centers[work, "tile16", count] for count in counts)
        speed = one / sixteen
        rows.append((LABELS[work], f"{width} × {height}, {spp}, {depth}",
                     *(f"{v * 1000:.1f}" for v in (one, two, four, eight, sixteen)),
                     f"{speed:.2f}×", f"{100 * speed / effective[work, 'tile16', 16]:.1f}%",
                     f"{100 * (1 - sixteen / eight):.1f}%"))
    table(["BVH workload", "Dimensions, spp, depth", *counts, "Speedup at 16", "Efficiency at 16",
           "Time saved 8→16"], rows)


def main():
    parser = argparse.ArgumentParser(description="Validate the Stage 3 records and calculate statistics.")
    parser.add_argument("--principal", action="store_true", help="Print only the production README table.")
    args = parser.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    manifest = json.loads((HERE / "manifest.json").read_text(encoding="utf-8"))
    identities = json.loads((HERE / "provenance/identities.json").read_text(encoding="utf-8"))
    commands = [json.loads(line) for line in (HERE / "raw/invocations.jsonl").read_text(encoding="utf-8").splitlines()]
    if not args.principal:
        print("# Stage 3 benchmark statistics\n\nDerived from the [raw records](raw/) by [calculate.py](calculate.py).")
    for name, setup in manifest.items():
        contexts, cells = load_series(name, setup, identities, [c for c in commands if c["series"] == name])
        centers = {key[:3]: median(t for t, _ in trials.values()) for key, trials in cells.items()}
        effective = {key[:3]: key[3] for key in cells}
        assert len(centers) == len(cells), name
        if name == "strong" and args.principal:
            production({work: contexts[work] for work in setup["workloads"]}, centers, effective)
        if args.principal:
            continue
        detailed(name, cells, centers, effective)
        if name == "strong":
            print("\n### Render time saved from 8 to 16 participants\n")
            table(["Workload", "Policy", "Saved ms", "Saved %"], [
                (LABELS[work], LABELS[policy], f"{(eight - sixteen) * 1000:.3f}",
                 f"{100 * (1 - sixteen / eight):.1f}%")
                for (work, policy, count), eight in sorted(centers.items()) if count == 8
                for sixteen in (centers[work, policy, 16],)])
        if name == "schedulers":
            works = tuple(setup["workloads"])
            print("\n### Geometric mean ratios to 16 × 16\n")
            rankings = []
            for policy in setup["policies"]:
                ratios = {w: [centers[w, policy, count] / centers[w, "tile16", count]
                              for count in (4, 8, 16)] for w in works}
                overall = geometric_mean(ratio for scene in ratios.values() for ratio in scene)
                rankings.append((LABELS[policy], f"{overall:.5f}",
                                 *(f"{geometric_mean(ratios[w]):.5f}" for w in works)))
            table(["Policy", "Overall", *(LABELS[w] for w in works)], rankings)


if __name__ == "__main__":
    main()
