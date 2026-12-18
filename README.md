# Physically Based Path Tracer in Modern C++

[![CI](https://github.com/aliarslanpay/physically-based-path-tracer/actions/workflows/ci.yml/badge.svg)](https://github.com/aliarslanpay/physically-based-path-tracer/actions/workflows/ci.yml)

A compact CPU renderer built around a tested Monte Carlo path-tracing core. The project ingests indexed triangle meshes from OBJ files and can traverse the same immutable primitive set through either a brute-force linear accelerator or a deterministic bounding volume hierarchy (BVH).

The implementation focuses on geometry representation, computational robustness, and reproducible CPU rendering, with measured results for BVH acceleration and parallel execution.

## Example Renders

| Project-owned OBJ mesh | Cornell-style enclosure |
| --- | --- |
| ![A faceted blue gem loaded from an OBJ file](docs/images/mesh.png) | ![Enclosed diffuse scene with an emissive ceiling and color bleeding](docs/images/cornell.png) |
| 480×270, 96 spp, depth 12, BVH | 360×360, 256 spp, depth 14 |

| Material showcase | Individual triangle geometry |
| --- | --- |
| ![Diffuse, dielectric, metal, and emissive spheres](docs/images/materials.png) | ![Three individually intersected triangle primitives](docs/images/triangles.png) |
| 480×270, 128 spp, depth 12 | 480×270, 64 spp, depth 12 |

The renderer-generated P6 PPM files are committed in [`output/`](output/). The PNG copies are conversions of those exact outputs for browser-friendly display. All curated renders use seed `42` and the scene exposure defaults.

The mesh model in [`assets/models/faceted_gem.obj`](assets/models/faceted_gem.obj) was created specifically for this project. It is not an externally sourced or relicensed asset.

## Features

- Iterative Monte Carlo path integration with indirect illumination and bounded path depth
- Stochastic subpixel anti-aliasing and deterministic per-pixel/per-sample RNG streams
- Optional deterministic multithreaded rendering
- Lambertian cosine-weighted hemisphere sampling
- Metallic reflection with bounded roughness perturbation
- Ideal dielectric refraction with Snell's law, total internal reflection, and Schlick Fresnel selection
- One-sided or two-sided emissive materials
- Analytical sphere and two-sided Möller–Trumbore triangle intersections
- Shared immutable indexed triangle-mesh representation
- Dependency-free OBJ subset loader with positive/negative indexing and polygon fan triangulation
- Robust axis-aligned bounding boxes using explicit parallel-slab handling
- Deterministic median-split BVH construction and nearest-hit traversal pruning
- Runtime-selectable `linear` and `bvh` traversal over the same primitive objects
- Linear accumulation, exposure, Reinhard tone mapping, sRGB transfer, and 8-bit PPM output
- 120 internal automated test cases plus executable-level render regressions
- Dedicated Release-mode acceleration and render scaling benchmarks with exactness checks

## Architecture

The renderer remains independent of acceleration details. A scene first owns an immutable primitive set; an accelerator is then built and exposed through the existing `Hittable` intersection interface.

```mermaid
flowchart TD
    Input["OBJ or procedural geometry"] --> Mesh["Shared immutable mesh data"]
    Mesh --> Primitives["Shared immutable primitives"]
    Primitives --> Linear["Linear traversal"]
    Primitives --> Build["Deterministic BVH build"]
    Build --> Bvh["BVH traversal"]
    Linear --> Renderer["Path tracer"]
    Bvh --> Renderer
    Renderer --> Output["Linear accumulation → tone map → PPM"]
```

| Component | Responsibility |
| --- | --- |
| `core` | Vectors, rays, intervals, numerical constants, deterministic RNG, sampling, and CLI data |
| `geometry` | `Hittable`, hit records, AABBs, spheres, standalone triangles, mesh triangles, linear lists, and BVH |
| `io` | Strict, testable OBJ subset parsing |
| `materials` | Emission and scatter contracts plus Lambertian, metal, dielectric, and emissive models |
| `rendering` | Camera rays, iterative path integration, image storage, color processing, and PPM output |
| `scenes` | Reproducible showcase scenes and deterministic height-field generation |
| `benchmarks` | Verified traversal, full-render acceleration, and parallel scaling measurements |

`HittableList` owns `std::shared_ptr<const Hittable>` values. A linear accelerator copies those shared handles; a BVH reorders handles into deterministic leaves. No geometry is duplicated. Each `MeshTriangle` shares one immutable `TriangleMeshData` object and keeps only its triangle-specific precomputed intersection data and bounds.

Geometry objects continue to own immutable materials through `std::shared_ptr<const Material>`. A `HitRecord` carries a non-owning `const Material*` only during traversal, while the owning geometry outlives every traced path.

## Rendering Approach

For each pixel, the renderer derives an independent RNG stream for every sample, jitters the primary camera ray, and iteratively follows the path up to the configured depth. At every hit it adds emitted radiance, samples the material, and updates path throughput. Missing geometry contributes the configured environment.

Parallel rendering uses dynamic 16 × 16 tiles, clipped at image edges. The caller and scoped `std::jthread` workers claim tiles from a shared atomic counter. The caller joins the workers before the image is returned. The default serial path renders directly on the caller without launching workers.

Lambertian directions use a cosine-weighted hemisphere distribution, so the BRDF/cosine/PDF ratio reduces to albedo in the throughput update. Path termination remains deterministic maximum depth; Russian roulette is not implemented.

Explicit light sampling and multiple importance sampling are outside the current scope. Small emitters therefore converge more slowly because they are found through BSDF sampling alone.

## Geometry and AABBs

`Sphere`, `Triangle`, `MeshTriangle`, `HittableList`, and `Bvh` all provide finite bounding boxes through the `Hittable` contract.

- Sphere bounds are the center ± radius cube, widened by a few ulps to cover rounding in the intersection test.
- Standalone and mesh triangles expand vertex extrema to cover the barycentric tolerance and the minimum box extent.
- Empty lists/BVHs return an invalid empty bound rather than fabricated finite geometry.
- Box union, centroid, extent, longest axis, surface area, containment, and slab intersection are independent testable operations.

The slab test treats an axis as parallel only when its direction component is exactly zero. A parallel ray must already lie inside that slab. Slab intervals include boundary contact and allow for rounding in the entry and exit parameters.

## BVH

The BVH uses a flat node array with recursive construction and traversal:

1. Cache every primitive's AABB and centroid once.
2. Compute primitive and centroid bounds for the current range.
3. Select the longest centroid-bounds axis, with deterministic X/Y/Z tie behavior.
4. Sort by centroid on that axis and break equal keys with original primitive index.
5. Split at the median until a leaf contains at most four primitives.

All-equal centroids are valid: original indices provide a deterministic median partition. A reproducible structure hash is exposed for tests.

Traversal first tests the node AABB. Internal nodes order children by the sign of the ray direction on the split axis and use the closest hit so far to prune later visits. Both accelerators return the smallest finite `t` strictly inside the caller's interval. At equal `t`, the primitive that occurs first in the original list wins.

## OBJ Support

The loader intentionally implements a documented subset rather than silently approximating the full OBJ/MTL ecosystem.

Supported statements:

- `v x y z`
- `vt u [v] [w]`
- `vn x y z`
- `f ...`
- safely ignored metadata: `o`, `g`, `s`, `l`, and `p`

Supported face tokens:

```text
v
v/vt
v//vn
v/vt/vn
```

Both one-based positive indices and negative relative indices are resolved independently for positions, texture coordinates, and normals. Index zero and out-of-range references are errors. Faces with more than three vertices are triangulated as a fan. This is suitable for simple convex polygons; robust concave-polygon triangulation is not attempted.

Normals and texture coordinates are parsed, validated, indexed, and retained in shared mesh data. Stage 2 shading intentionally uses geometric face normals; interpolated smooth normals and texture sampling are not implemented. `mtllib` and `usemtl` produce explicit unsupported-feature errors. MTL files, textures, texture mapping, and per-face material assignment are outside the current scope.

Malformed numbers, NaN/infinity, missing files, invalid face syntax, zero indices, bad ranges, degenerate triangles, and unsupported critical statements fail with source/line context.

## Numerical Robustness

Numerical policy remains centralized in [`constants.hpp`](include/pathtracer/core/constants.hpp):

- scattered rays are offset to the outgoing side of the surface;
- traversal enforces a separate minimum accepted hit distance;
- zero and non-finite directions are rejected before normalization-sensitive operations;
- nearly parallel triangle rays use a scale-aware determinant threshold;
- zero-area geometry and non-finite OBJ coordinates fail during load/construction;
- triangle bounds cover the barycentric edge tolerance and retain the minimum thickness;
- the sphere discriminant switches to a cross-product form when the usual one would cancel, and a small root is recovered from the product of the roots;
- AABB slab tests explicitly handle parallel rays;
- non-finite or negative color channels are sanitized before encoding.

## Reproducibility and Equivalence

The default seed is `42`. SplitMix64 combines the base seed with pixel coordinates and sample index, then initializes a local `std::mt19937_64`. Uniform doubles are constructed directly from the upper 53 engine bits.

BVH construction and traversal do not consume random values, so acceleration mode cannot perturb stochastic sample streams. Tests compare linear and BVH hit/miss, closest `t`, hit point, normal, face orientation, and material identity over deterministic ray sets. A separate executable regression renders the OBJ mesh through both modes and requires byte-identical PPM hashes.

Parallel rendering changes the order in which pixels are visited. Each pixel retains its sample order and accumulation, so successful renders agree bit for bit for fixed render inputs, build, and floating-point environment. Tests verify the accumulated channel bits, sample coverage and encoded PPM bytes against serial rendering. Parallel calls require immutable scene data and reentrant geometry and materials. Custom implementations must give consistent results for the same arguments and RNG state to preserve determinism.

## Build

Requirements:

- CMake 3.20 or newer
- A C++20 compiler (GCC, Clang, or recent MSVC)

Debug build with warnings as errors:

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Debug \
  -DPATHTRACER_WARNINGS_AS_ERRORS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Release build, including the benchmark targets:

```bash
cmake -S . -B build-release \
  -DCMAKE_BUILD_TYPE=Release \
  -DPATHTRACER_WARNINGS_AS_ERRORS=ON
cmake --build build-release -j
```

Warnings are enabled per target. GCC and Clang use `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow`; MSVC uses `/W4 /permissive-`.

## Run

BVH is the default accelerator:

```bash
./build-release/pathtracer --scene materials --output output/materials-demo.ppm
./build-release/pathtracer --scene cornell --output output/cornell-demo.ppm
./build-release/pathtracer --scene triangles --output output/triangles-demo.ppm
./build-release/pathtracer --scene mesh --accel bvh --output output/mesh-bvh-demo.ppm
```

Run the exact same mesh through brute-force traversal:

```bash
./build-release/pathtracer --scene mesh --accel linear --output output/mesh-linear-demo.ppm
```

Set the total number of render participants with `--threads`. The caller counts as one participant. Omission and `--threads 1` both use the serial path. `--threads 0` uses the hardware concurrency hint and falls back to one if the hint is unavailable. Requests are limited to 256 and the effective count is capped by the available work. The CLI reports both counts.

```bash
./build-release/pathtracer --scene materials --threads 8 --output output/materials-threaded.ppm
./build-release/pathtracer --scene materials --threads 0 --output output/materials-auto.ppm
```

Override the presentation settings:

```bash
./build-release/pathtracer \
  --scene mesh \
  --accel bvh \
  --width 800 \
  --samples 32 \
  --depth 10 \
  --seed 42 \
  --output output/mesh-custom.ppm
```

Use `./build-release/pathtracer --help` for all options. Unknown scenes, accelerators, options, or invalid values return a non-zero exit code with an explanatory message.

## Tests

```bash
ctest --test-dir build --output-on-failure
```

The internal test executable contains **120 focused cases**:

- the original 47 Stage 1 math, geometry, material, renderer, color, RNG, camera, and CLI cases;
- AABB hits, misses, inside rays, negative directions, parallel slabs, boundaries, interval clipping, union, centroids, axes, and geometry containment;
- empty/single/multiple BVHs, closest hit, root bounds, deterministic hashes, degenerate/equal centroid keys, and linear equivalence;
- linear/BVH agreement on grazing, edge, and equal-`t` hits, and sphere roots for distant or near-surface origins;
- OBJ triangles, quads, polygons, four face syntaxes, negative indices, metadata, malformed input, invalid ranges, unsupported materials, and missing files;
- shared mesh ownership, geometric-normal policy, procedural mesh counts, and exact linear/BVH render equality.
- exact serial and parallel sample streams and color channels, tile coverage, worker counts, exception cleanup, and concurrent render calls.

CTest defines seven entries:

1. internal unit tests;
2. fixed-seed deterministic render regression;
3. OBJ mesh linear/BVH PPM equivalence;
4. invalid-width CLI behavior;
5. invalid-accelerator CLI behavior.
6. parallel render PPM equivalence and participant diagnostics.
7. invalid thread-count CLI behavior.

## Benchmarking

### Stage 2 — BVH acceleration

The benchmark executable uses the same immutable primitive set and ray ordering for both accelerators. It measures traversal independently from rendering, performs one traversal warm-up, reports the median of repeated runs, verifies hit count/checksum equivalence, and fails if full-render images differ. PPM encoding and file I/O are excluded from render timings.

Run it from a Release build:

```bash
./build-release/pathtracer_benchmark
```

A smaller smoke workload is available as `./build-release/pathtracer_benchmark --quick`.

Run `./build-release/pathtracer_bvh_workloads` for focused traversal comparisons on small sphere scenes, overlapping bounds, and several ray distributions. It checks each ray against linear traversal before timing and reports batch medians and primitive calls per ray as CSV.

Measured environment:

- OS: Windows
- CPU: 11th Gen Intel(R) Core(TM) i7-11800H @ 2.30 GHz
- CPU topology: 8 cores / 16 logical processors
- Toolchain: MSYS2 UCRT64
- Compiler: GCC 16.2.0
- Build: Release (`NDEBUG`), single-threaded
- Workload: deterministic 70×70-cell triangulated height field
- Primitives: 9,800 triangles
- Rays: 20,000
- Traversal: 5 timed runs per invocation, median after one warm-up
- Render: 96×54, 1 spp, depth 2, seed 42, 3 timed runs per invocation
- Independent benchmark invocations: 3

Across the three independent invocations, traversal speedup ranged from
`238.04×` to `251.41×`, with a median of `239.03×`. Full-render computation
speedup ranged from `108.98×` to `110.95×`, with a median of `109.77×`.

| Measurement | Linear range | BVH range | Median speedup |
| --- | ---: | ---: | ---: |
| Intersection traversal | 1.920546–2.003430 s | 0.007969–0.008260 s | 239.03× |
| Full render computation | 0.680571–0.701086 s | 0.006245–0.006334 s | 109.77× |

BVH construction took `0.007861–0.010745 s` across the three invocations and
produced 7,311 nodes. Every run reported 11,787 hits, the same query checksum,
the same image checksum, and exact linear/BVH full-render image equality.

The complete measurement record is committed in
[`benchmarks/results/stage2_windows_msys2_ucrt64_gcc16.txt`](benchmarks/results/stage2_windows_msys2_ucrt64_gcc16.txt).

These figures describe this specific machine and deterministic workload; they
are not general BVH performance claims. The large difference is expected
because linear traversal tests every one of 9,800 triangles per query, while
the BVH rejects spatially unrelated primitive ranges.

### Stage 3 — Render scaling

`pathtracer_render_scaling` compares participant counts within one Release build. It checks every warm-up and timed image's dimensions and accumulated channel bits against an untimed serial reference, then writes the trial order, exactness results and per-count statistics as CSV.

```bash
./build-release/pathtracer_render_scaling --quick
./build-release/pathtracer_render_scaling --scene cornell --accel bvh --width 320 --samples 12 --depth 10 --seed 1729 --threads 1,2,4,8,16 --warmups 1 --repetitions 3 --order-seed 31853
./build-release/pathtracer_render_scaling --help
```

The benchmark accepts `--scene` (`materials`, `cornell`, `triangles`, `mesh`, or `mesh-benchmark`), `--accel` (`linear` or `bvh`), `--width`, `--samples`, `--depth`, `--seed`, `--threads`, `--warmups`, `--repetitions`, `--order-seed`, `--quick`, and `--help` (`-h`). Give `--threads` a comma-separated list of unique counts from 0 to 256, with 0 for automatic selection. Include 1 for the speedup baseline. `--quick` defaults to width 37, 2 spp, depth 3, zero warm-ups, one measured repetition and counts `1,4,256`. Explicit options override the quick defaults.

The measurements below used an Intel Core i7-11800H with eight physical cores and sixteen logical processors, Windows x64, GCC 16.2.0 (MSYS2 UCRT64), and a C++20 Release build with `-O3 -DNDEBUG`. Runs were unpinned, on AC power with the High performance power plan, and used render seed 1729. Each workload used two blocks with one warm-up and three measured repetitions per count per block. Requested and effective participant counts matched throughout.

Timings include image allocation, worker startup, scheduling, rendering and joining. Scene and camera setup, acceleration construction, verification, encoding and file I/O are outside the timed interval. The table shows median render milliseconds for dynamic 16 × 16 tiles. Speedup uses the same-build one-participant median, and efficiency divides speedup by the effective count.

| BVH workload | Dimensions, spp, depth | 1 | 2 | 4 | 8 | 16 | Speedup at 16 | Efficiency at 16 | Time saved 8→16 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Materials | 440 × 248, 26, 8 | 2382.9 | 1203.9 | 630.9 | 380.8 | 268.4 | 8.88× | 55.5% | 29.5% |
| Cornell | 320 × 320, 12, 10 | 2312.1 | 1194.2 | 627.4 | 381.8 | 292.6 | 7.90× | 49.4% | 23.4% |
| Procedural mesh | 420 × 236, 26, 8 | 2271.7 | 1144.9 | 608.5 | 340.4 | 260.2 | 8.73× | 54.6% | 23.5% |

The scheduler screen compared dynamic rows and 8 × 8, 16 × 16 and 32 × 32 tiles. The roughly 1% aggregate advantage of 8 × 8 reversed on Materials, and the focused Materials repeat split evenly at 4, 8 and 16 participants. The renderer retains dynamic 16 × 16 tiles.

These results describe parallel execution with the BVH fixed on one host. The Stage 2 figures measure the effect of replacing linear traversal with the BVH. Run-to-run variation and unobserved thread placement limit conclusions about tile size and SMT. The [benchmark record](benchmarks/results/stage3/README.md) includes replay instructions, [detailed ranges and MAD](benchmarks/results/stage3/statistics.md), [raw timings](benchmarks/results/stage3/raw/), and [channel-bit and PPM digests](benchmarks/results/stage3/raw/equivalence.csv).

## Current Scope and Limitations

Implemented in the current stage:

- indexed triangle meshes and shared mesh memory;
- dependency-free OBJ subset ingestion;
- finite geometry bounds and robust slab intersection;
- selectable linear or deterministic BVH traversal;
- measured single-threaded acceleration.
- deterministic tile-based multithreaded rendering.

Not implemented:

- thread pools or OpenMP.
- SAH construction; the BVH uses largest-axis centroid median splits;
- smooth-normal interpolation;
- textures, normal maps, MTL materials, or glTF;
- Cook–Torrance/GGX microfacet materials;
- explicit light sampling or MIS;
- CUDA, OptiX, Vulkan, OpenGL, or another GPU backend;
- animation or skeletal meshes.

## Planned Extensions

Future performance work can profile BVH traversal, shading, and image accumulation.

Advanced microfacet shading, explicit light sampling/MIS, texture mapping, and optional GPU work remain separate graphics-quality/backend stages.
