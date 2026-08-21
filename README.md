# Physically Based Path Tracer in Modern C++

A compact CPU renderer built around a clean, testable Monte Carlo path-tracing core. The project uses C++20, supports sphere and triangle geometry, models four fundamental material behaviors, and produces deterministic PPM images from reproducible per-sample random streams.

This repository is deliberately focused on renderer fundamentals. It does not yet include mesh loading, spatial acceleration, multithreading, explicit light sampling, or a GPU backend; those are planned as later, measurable extensions rather than partially implemented features.

## Example Renders

| Material showcase | Cornell-style enclosure | Triangle geometry |
| --- | --- | --- |
| ![Diffuse, dielectric, metal, and emissive spheres](docs/images/materials.png) | ![Enclosed diffuse scene with an emissive ceiling and color bleeding](docs/images/cornell.png) | ![Three individually intersected triangle primitives](docs/images/triangles.png) |
| 480×270, 128 spp, depth 12 | 360×360, 256 spp, depth 14 | 480×270, 64 spp, depth 12 |

The renderer-generated P6 PPM files are committed in [`output/`](output/). The PNG copies above are conversions of those exact outputs for browser-friendly README display. All three renders use seed `42` and the scene exposure defaults.

## Features

- Iterative Monte Carlo path integration with indirect illumination and bounded path depth
- Stochastic subpixel anti-aliasing
- Cosine-weighted hemisphere sampling for Lambertian reflection
- Ideal dielectric transmission using Snell's law, total internal reflection, and Schlick Fresnel selection
- Metallic reflection with bounded roughness perturbation
- One-sided or two-sided emissive materials
- Analytical ray-sphere intersection
- Two-sided Möller–Trumbore ray-triangle intersection, including edge hits and degenerate-input rejection
- Linear radiance accumulation followed by explicit averaging, exposure, Reinhard tone mapping, sRGB transfer, and 8-bit quantization
- Stable `std::mt19937_64` bit-to-double mapping and independently derived RNG streams for every pixel/sample pair
- Dependency-free CLI and binary P6 PPM output
- Standard-library-only renderer core with automated math, geometry, material, numerical, CLI, and end-to-end tests

## Architecture

The source is separated by responsibility without introducing a framework around a small renderer:

| Component | Responsibility |
| --- | --- |
| `core` | Vectors, rays, intervals, numerical constants, deterministic RNG, and sampling helpers |
| `geometry` | `Hittable` contract, closest-hit records, spheres, triangles, and scene aggregation |
| `materials` | Emission and scatter contracts plus Lambertian, metal, dielectric, and emissive models |
| `rendering` | Camera ray generation, iterative path integration, image storage, color processing, and PPM output |
| `scenes` | Three reproducible procedural scene definitions and their presentation defaults |
| `cli` | Validated command-line overrides with actionable error messages |

```mermaid
flowchart TD
    Camera["Camera + pixel jitter"] --> Ray["Primary ray"]
    Ray --> Hit["Closest scene hit"]
    Hit --> Material["Emission + material scatter"]
    Material --> Path["Path throughput"]
    Path --> Hit
    Path --> Accumulation["Linear sample accumulation"]
    Accumulation --> Output["Exposure → Reinhard → sRGB → PPM"]
```

Scene geometry owns immutable materials through `std::shared_ptr<const Material>`. A `HitRecord` keeps a non-owning `const Material*` only for the duration of tracing; the owning geometry and scene outlive every path. Geometry itself is uniquely owned by `HittableList`.

`Point3` and `Color` are semantic aliases of `Vec3`. They intentionally share the same compact value representation and arithmetic in this stage; role-specific function signatures and names retain meaning without introducing wrapper conversions throughout the hot path.

## Rendering Approach

For each pixel, the renderer creates an independent RNG stream for every sample, jitters the camera ray within the pixel, and iteratively follows the path up to the configured depth.

At each hit it:

1. adds emitted radiance multiplied by the current path throughput;
2. asks the material for a scattered ray and attenuation;
3. updates throughput and continues, or stops when the material absorbs the path.

Missing geometry contributes the configured environment background. Lambertian directions follow a cosine-weighted hemisphere distribution, so the BRDF/cosine/PDF ratio reduces to the surface albedo used in the throughput update. The current integrator uses deterministic maximum-depth termination; Russian roulette is intentionally not included yet.

Explicit light sampling and multiple importance sampling are outside the current scope. Consequently, small emitters converge slowly when they are discovered only through BSDF sampling. The Cornell-style scene uses a broad ceiling emitter to keep that limitation visible but manageable.

## Geometry

`Sphere` solves the analytical quadratic in half-`b` form and selects the nearest root inside the requested `Interval`. It handles tangent hits, inside-origin rays, invalid directions, and consistently oriented face normals.

`Triangle` precomputes its edges and geometric normal, rejects zero-area construction, and uses a scale-aware Möller–Trumbore determinant test. Barycentric checks accept boundary hits within a small named tolerance, and the primitive remains two-sided; `HitRecord::set_face_normal` orients the shading normal against the incoming ray.

## Numerical Robustness

Numerical policy is centralized in [`constants.hpp`](include/pathtracer/core/constants.hpp):

- scattered rays are offset to the side of the surface they enter using the outgoing direction;
- the scene traversal also enforces a small minimum accepted hit distance;
- zero or non-finite directions are rejected before normalization-sensitive operations;
- nearly parallel triangle rays use a determinant threshold relative to input scale;
- degenerate triangles and invalid primitive/camera configurations fail at construction;
- refraction clamps small negative round-off before the square root;
- non-finite or negative color channels are sanitized before output encoding.

The origin offset and minimum hit distance are separate, named safeguards rather than duplicated literals in primitive implementations.

## Reproducibility

The default seed is `42` and can be changed with `--seed`. A SplitMix64-based derivation combines the base seed with pixel coordinates and sample index, then initializes that sample's local `std::mt19937_64` engine. Uniform doubles are constructed directly from the upper 53 engine bits instead of relying on implementation-specific `std::uniform_real_distribution` mappings.

This makes a fixed build/configuration repeatable and keeps random streams independent of traversal order—a useful property when tile-based multithreading is added later. The automated regression test renders the same tiny scene twice and compares the complete PPM hashes.

## Build

Requirements:

- CMake 3.20 or newer
- A C++20 compiler (GCC, Clang, or recent MSVC)

Debug build and tests:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
ctest --test-dir build --output-on-failure
```

To make supported compiler warnings fatal during development:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug \
  -DPATHTRACER_WARNINGS_AS_ERRORS=ON
cmake --build build -j
```

Release build:

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release -j
```

Warnings are enabled per target. GCC and Clang builds use `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow`; MSVC builds use `/W4 /permissive-`.

## Run

Render with a scene's presentation defaults:

```bash
./build-release/pathtracer --scene materials
./build-release/pathtracer --scene cornell
./build-release/pathtracer --scene triangles
```

Override the principal render settings:

```bash
./build-release/pathtracer \
  --scene cornell \
  --width 800 \
  --samples 64 \
  --depth 12 \
  --seed 42 \
  --exposure 1.35 \
  --output output/cornell-custom.ppm
```

Use `./build-release/pathtracer --help` for the complete option list. Invalid values and unknown options return a non-zero exit code with an explanatory message.

To reproduce the curated PPM examples:

```bash
./build-release/pathtracer --scene materials --samples 128
./build-release/pathtracer --scene cornell --samples 256
./build-release/pathtracer --scene triangles --samples 64
```

## Tests

```bash
ctest --test-dir build --output-on-failure
```

The test executable currently contains 47 focused cases covering:

- vector arithmetic, normalization, reflection, refraction, and invalid inputs;
- ray and interval semantics;
- sphere intersections, misses, tangency, inside rays, and face orientation;
- triangle hits, misses, barycentric boundaries, parallel rays, back faces, and degeneracy;
- material roughness bounds, Fresnel endpoints, total internal reflection, emission, and diffuse hemisphere sampling;
- deterministic RNG behavior and per-sample seed derivation;
- camera validation and image aspect calculation;
- averaging, tone mapping, sRGB transfer, quantization sanitization;
- CLI parsing and invalid-input rejection;
- fixed-seed in-memory render reproducibility.

CTest also runs an executable-level deterministic render regression and a negative CLI test. The regression uses a tiny fixed-seed render, checks that two complete PPM files have equal SHA-256 hashes, and verifies that the output is non-empty.

## Current Scope

This stage establishes a correct renderer core and a clean extension boundary. Intersections are currently linear in the number of scene primitives. Material evaluation is deliberately limited to diffuse, perturbed mirror, ideal dielectric, and emission behavior. PPM is the only renderer output format.

No performance benchmark is claimed at this stage: without acceleration structures or parallel execution, a timing number would describe the intentionally minimal baseline rather than an optimized renderer.

## Planned Extensions

- Triangle mesh representation and OBJ loading
- Axis-aligned bounding boxes and BVH acceleration
- Multithreaded tile rendering with schedule-independent sample streams
- Reproducible performance benchmarking
- Microfacet BRDFs such as GGX
- Explicit light sampling and multiple importance sampling
- Optional GPU backend

BVH, mesh loading, multithreading, advanced GGX PBR, MIS, CUDA, OptiX, Vulkan, and OpenGL are **not** implemented in the current version.
