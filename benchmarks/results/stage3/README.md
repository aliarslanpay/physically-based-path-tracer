# Stage 3 CPU render scaling

This record covers dynamic 16 × 16 tiling and the scheduler comparison behind its retention. The measurements used an Intel Core i7-11800H (8 cores, 16 logical processors), Windows x64 build 26300, MSYS2 UCRT64 GCC 16.2.0, CMake 4.4.2 and Ninja, and a C++20 Release build with `-O3 -DNDEBUG` and warnings as errors. Execution was unpinned on AC power with the High performance power plan and a render seed of 1729. [Host snapshots](provenance/host.json) · [Compiler and linker commands](provenance/gcc-build-commands.txt)

## Historical records

| Series | Policies | Blocks | Warm-ups / trials per count and invocation | Recorded warm-ups / trials |
| --- | --- | ---: | ---: | ---: |
| [Strong scaling](raw/strong.csv) | 16 × 16 and 8 × 8 | 2 | 1 / 3 | 60 / 180 |
| [Scheduler screen](raw/schedulers.csv) | Rows, 8 × 8, 16 × 16, 32 × 32 | 4 | 1 / 2 | 144 / 288 |
| [Materials repeat](raw/materials-repeat.csv) | 16 × 16 and 8 × 8 | 4 | 1 / 2 | 24 / 48 |

The [series manifest](manifest.json) records the inputs and seeds. Each raw row includes the workload, block, policy, input settings, source and executable IDs, requested and effective counts, invocation and trial order, and duration in seconds. The [invocation log](raw/invocations.jsonl) retains arguments, realized process order, timestamps and exit status. Its executable paths are relative to the historical repository root. The raw CSV records retain the original timing values.

`std::chrono::steady_clock` brackets the call to `pt::render`, including allocation, worker startup, scheduling, rendering and joining. Scene and camera setup, acceleration construction, serial reference generation, image verification, encoding, file I/O and reporting occur outside that interval. Each warm-up and timed trial had to match its same-build serial reference channel for channel before the benchmark emitted CSV.

Medians, minima, maxima and median absolute deviations (MAD) pool the measured trials. Speedup divides the same-build one-participant median by the median at the specified request. Efficiency divides that ratio by the effective count. The time saved from eight to sixteen is `100 × (1 − median16 / median8)`. The paired comparisons match by workload, block, requested count and round. Screening pairs can have intervening invocations. The two policy invocations for each workload and block were adjacent in strong scaling and in the Materials repeat. The screening score is the geometric mean of the nine candidate-to-16 × 16 cell median ratios. [Calculated statistics](statistics.md)

Production speedup at sixteen ranged from 7.90× to 8.88×, and render time fell by 23.4% to 29.5% from eight to sixteen participants. The screen gave 8 × 8 a geometric mean time ratio of 0.99005, with higher median times overall on Materials and lower times on Cornell and the procedural mesh. The Materials repeat gave 8 × 8 four wins in eight matched trials at each of 4, 8 and 16 participants. Results reflect one host, three primary workloads and a fixed toolchain. Placement, sustained frequency and temperatures were unobserved, and the matched deltas are descriptive. [Detailed statistics](statistics.md)

The Materials 8 × 8 strong-scaling median at four participants is 632.34975 ms from the raw trials, displayed as 632.3 ms by rounding once. The historical report displayed 632.4 ms and described the screening invocations as consecutive. The publication uses the recorded run order and the original trial values.

## Source and build provenance

The measured executables used reviewed revision `a30074899d265c60f02a5b36628ce3788ed5ef9b` plus the original [tracked integration patch](patches/stage3b-tracked.patch) and [benchmark source patch](patches/stage3b-benchmark.patch). The [rows](patches/rows.patch), [8 × 8](patches/tile8.patch), and [32 × 32](patches/tile32.patch) patches apply on top. Their scheduler differences are in `src/render_work.hpp`. Their test changes accommodate the different grid shapes.

[Historical identities](provenance/identities.json) map the five builds to their source manifests and to the SHA-256 digests of the original executables. `build_id` in a timing row identifies the original benchmark executable. `build_id` in a direct comparison row identifies that build's `dump_render` executable. The source IDs hash the ordered manifest of `include`, `src`, `assets` and `benchmarks` files, with LF separators and no final newline. The patches preserve the benchmark, CMake and test inputs. The command log uses `${SOURCE}`, `${UCRT64_BIN}` and `${SYSTEM32}` for machine-specific paths. All four historical benchmark builds used equivalent command lines after source path substitution. Fresh binary digests can vary with checkout path and toolchain.

The timing binaries predate the final stdout flush and stream check. The original tools are identified by their [file digests](provenance/historical-tools.sha256). The published replay and calculation tools were written for this record. The retained benchmark smoke test adds an optimization guard and pipe checks. The [C++ image dump harness](dump_render.cpp) is the original source.

## Reproduce from a checkout

From the repository root, use Python 3.10 or later. On systems with a `python3` command, use it in place of `python`.

```bash
python -B benchmarks/results/stage3/calculate.py --principal
python -B benchmarks/results/stage3/calculate.py
```

Use the [Release build](../../../README.md#build) to smoke-test the current benchmark. Use the `.exe` path on Windows.

```bash
python -B benchmarks/results/stage3/check_benchmark.py build-release/pathtracer_render_scaling
```

For historical source replay, put Git, CMake, Ninja, and a GNU-style C++20 compiler driver on `PATH`. Use an MSYS2 UCRT64 environment with GCC 16.2.0 to match the measurements. The build command takes `--cxx` to select a compiler and `--jobs` to set build concurrency. Use a fresh `build-*` directory. The script archives the baseline from local Git history, applies the publication patches in scratch, and verifies the recorded source inputs, accepting LF or CRLF checkouts.

```bash
python -B benchmarks/results/stage3/reproduce.py build-stage3-replay build
python -B benchmarks/results/stage3/reproduce.py build-stage3-replay verify
python -B benchmarks/results/stage3/reproduce.py build-stage3-replay materials-repeat --invocation 1
```

`verify` regenerates the [12 direct comparisons](raw/equivalence.csv) on the three principal workloads. It checks full interleaved RGB channel representations and P6 bytes against a freshly built Stage 3A one-participant reference from the same toolchain. Add `--historical-digests` to compare with the historical Windows GCC digests as well. The channel payload uses native byte order, and compiler and floating-point differences can affect digests.

The replay command above runs one recorded Materials invocation. The subcommands `strong`, `schedulers` and `materials-repeat` each accept `--invocation` to select a process or can replay their full series. New CSV files stay in the scratch directory. The recorded order is authoritative for the published measurements, and the benchmark's participant shuffle can vary by standard library. The Python verification commands require assertions to be enabled and exit immediately under `-O` or `-OO`.
