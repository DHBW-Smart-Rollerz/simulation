# Simulation performance

Use the [laptop baseline report](BASELINE_LAPTOP.md) for the pre-branch
revision, hardware and power settings, measured results, raw evidence, and
instructions for repeating the benchmark. This guide describes the existing
optimizations, earlier exploratory measurements, and further experiments.

## Comparing changes

Keep the hardware, power profile, software versions, road, display, launch
options, background workload, probes, and camera settings the same. Separate
cold-start and warm-cache measurements. Run the same workload at least five
times per variant, alternate baseline and candidate runs where practical, and
report each result plus the median and range.

Measure monotonic wall time to both ROS readiness and verified scene
completion, then real-time factor (RTF) over a steady-state window. In separate
runs, measure per-process CPU and memory, camera and IMU receive rates, frame
drops, and downstream perception performance. Probes and subscribers can
affect the workload. Check scene entities, camera output, and relevant
perception results before accepting a speedup.

The vehicle configures a 2064 × 1544 camera at 30 Hz and an IMU at 200 Hz;
the world requests a 1 ms physics step and RTF 1.0. These are simulation-time
targets, not proof of delivered wall-clock rates. Preserve camera resolution
and frame rate by default. Investigate reductions separately only if
calibration, detection quality, and latency are also evaluated.

Use the same-condition median for comparisons:

```text
change (%) = 100 * (candidate median - baseline median) / baseline median
```

Higher RTF is better; lower startup time and resource usage are generally
better. Agree on acceptance thresholds before testing. The pre-branch commit
is the end-to-end baseline; the legacy modes below are useful diagnostics but
do not replace measuring that commit.

## Startup paths and diagnostic options

The current `world_spawner` defaults to a source-aware road texture cache and
a persistent Gazebo spawn-service client. The first cache miss renders the road;
valid warm hits reuse the image. Source changes invalidate the cache, and
unseeded roads are always rendered. The service path waits for the road to
spawn, then submits signs and obstacles in bounded batches; each response is
checked. The default concurrency is four, and Gazebo may still serialize
insertion internally.

The original paths remain selectable for phase-level comparisons:

```bash
# Original rendering and serial, process-per-entity spawning
ros2 launch simulation simulation.launch.py rviz:=false \
  road_render_mode:=legacy entity_spawn_mode:=legacy

# Compare spawning with the same warm road cache
ros2 launch simulation simulation.launch.py rviz:=false \
  entity_spawn_mode:=legacy
ros2 launch simulation simulation.launch.py rviz:=false \
  entity_spawn_mode:=service spawn_concurrency:=4

# Compare rendering with the same spawn mode
ros2 launch simulation simulation.launch.py rviz:=false \
  road_render_mode:=legacy
ros2 launch simulation simulation.launch.py rviz:=false \
  road_render_mode:=cached
```

Record cache state and the `PERF` phase logs. A service-spawn entity timing
includes elapsed time from batch submission to its response; it is not an
isolated Gazebo processing duration. Test other concurrency values only with
the same scene and correctness checks.

For diagnosing image transport, `bridge_config_file` can select
[`ros_gz_bridge_no_camera.yaml`](config/ros_gz_bridge_no_camera.yaml), which
omits the camera image and camera-info ROS bridges but leaves the Gazebo
sensor enabled. This profile is **not functionally equivalent** to running
perception and does not measure the cost of camera rendering. `rviz:=false`
disables RViz, not the Gazebo GUI.

## Exploratory measurements: 4 November 2026

These are historical phase and diagnostic observations, not the controlled
five-run pre-branch laptop baseline. The runs used Linux, ROS 2 Jazzy, Gazebo
Sim 8, 12 logical CPUs, about 30 GiB RAM, and the default road without the
downstream stack. Gazebo GUI was enabled; RViz was disabled except in the
first startup row. GPU/display details, host load, and cold-cache effects were
not controlled. Do not treat these measurements as an end-to-end before/after
comparison or claim stable percentage savings from single runs.

### Startup phases

| Run | RViz | Camera bridge | Road load | Road render | Sum of 11 spawn calls | Full spawn phase |
|---|---:|---:|---:|---:|---:|---:|
| Initial default | on | on | 0.092 s | 4.873 s | 9.438 s | 14.349 s |
| Initial control | off | on | 0.117 s | 8.904 s | 7.711 s | 16.660 s |
| Initial comparison | off | off | 0.163 s | 8.497 s | 6.221 s | 14.761 s |
| Repeat control | off | on | 0.161 s | 10.832 s | 6.480 s | 17.364 s |
| Repeat comparison | off | off | 0.136 s | 7.160 s | 7.487 s | 14.680 s |

These sequential-spawn phase timings include road rendering but are not
launch-to-ready times. Expected entities were verified after spawning.

In another `rviz:=false` comparison, always-render took 9.838 s; three warm
cache hits took 0.008, 0.010, and 0.006 s. Their full spawn phases were 6.123,
6.565, and 6.391 s; the separate legacy full phase was 19.124 s. Spawn timing
varied, so the full-phase difference cannot all be attributed to caching.
A direct check measured 3.756 s to rebuild a cache and 0.005 s for a warm
lookup, compared with an earlier 4.185 s legacy render.

One same-session warm-cache comparison completed all 11 expected spawns:

| Spawn mode | Render | Entity spawning | Full spawn phase |
|---|---:|---:|---:|
| Legacy per-entity launch | 0.009 s | 6.189 s | 6.198 s |
| Persistent service, concurrency 4 | 0.006 s | 0.128 s | 0.134 s |

The service result includes response times. Repeat both modes before drawing
conclusions about typical savings. The 19.124 s legacy and 0.134 s optimized
full-phase observations came from separate, uncontrolled runs.

An earlier pilot was rejected because the scene query found only the ground
plane and vehicle. Its 35-second RTF sample had mean 0.678, minimum 0.143,
and maximum 1.374; its approximate 4.8 Hz camera probe was taken during
startup. Neither is used as a baseline.

### Image-bridge diagnostic

These 40-second RTF samples were taken with RViz off after scene creation;
CPU was sampled separately with `pidstat`. The bridge-off profile omitted
camera image and camera-info ROS bridges, not the Gazebo camera sensor.

| Profile | Run | RTF samples | Mean | Median | P95 | Bridge CPU |
|---|---:|---:|---:|---:|---:|---:|
| Camera bridges on | 1 | 363 | 0.778 | 0.818 | 1.155 | 111.2% |
| Camera bridges on | 2 | 383 | 0.852 | 0.998 | 1.102 | 115.72% |
| Camera bridges off | 1 | 365 | 0.968 | 1.000 | 1.208 | 39.32% |
| Camera bridges off | 2 | 415 | 0.938 | 0.999 | 1.116 | 33.38% |

CPU percentages are per logical core. Image bridging is a substantial bridge
CPU cost in these observations, but the samples do not establish it as the
largest overall RTF bottleneck. A raw image was about 9.56 MB; short probes
reported approximately 24–44 MB/s and 16–25 Hz. Subscriber overhead and host
load prevent treating these as a stable throughput baseline.

## Obstacle impact: 8 December 2026

This paired five-run comparison measures `runtime-investigation` before and
after adding one dynamic obstacle. Both variants used the same laptop, default
road, headless Gazebo, RViz disabled, and the original spawn paths:
`road_render_mode:=legacy` and `entity_spawn_mode:=legacy`. These options
explicitly bypass the road-render cache and service-spawn optimizations, so
those improvements were not active in either measurement.

The baseline source was `c942b70`, before obstacle support. The candidate
contained the obstacle feature through `18d7f7a`; the measured working tree
also included a manifest-only removal of a redundant dependency. The candidate
used `static_obstacle_count:=1`, `dynamic_obstacle_count:=1`, and
`randomize_dynamic_start:=false`. In the default road, the one non-parking
static count retains the authored road obstacle; the parking-space box is
always retained. The candidate therefore adds one moving box to the baseline
scene, increasing the expected model count from 13 to 14. The dynamic box
follows the right-lane route at 0.6 m/s with temporary pauses. Starts and pause
timing were deterministic for this comparison.

All five runs for each variant completed and verified their expected model
sets. Values below are medians with min–max ranges across five runs.

| Metric | Baseline | One dynamic obstacle | Change |
|---|---:|---:|---:|
| ROS ready | 3.656 s (2.793–3.676) | 3.626 s (2.850–3.656) | -0.84% |
| Scene ready | 14.968 s (14.133–15.765) | 14.296 s (13.987–14.544) | -4.49% |
| Window RTF | 0.99685 (0.99473–0.99907) | 0.99706 (0.99380–0.99822) | +0.02% |
| Median sampled RTF | 0.99976 (0.99973–0.99994) | 0.99980 (0.99973–0.99986) | +0.00% |

Steady-state RTF is effectively unchanged in this scenario. The lower
scene-ready median in the candidate is not evidence that the extra obstacle
improves startup: the runs were sequential and host load varied. This
benchmark verifies that the additional model appears in the scene; it does
not assert the obstacle's route or motion correctness. The earlier GUI run in
[`baseline/`](benchmarks/laptop-2026-12-08-obstacle-impact/baseline/run-1.json)
failed with the Snap `libpthread` `GLIBC_PRIVATE` error and is excluded. The
per-run JSON results, including all RTF samples, are committed in
[`baseline-headless-legacy/run-1.json`](benchmarks/laptop-2026-12-08-obstacle-impact/baseline-headless-legacy/run-1.json)
and
[`candidate-one-dynamic/run-1.json`](benchmarks/laptop-2026-12-08-obstacle-impact/candidate-one-dynamic/run-1.json),
with sibling files for runs 2–5. The corresponding `launch-*.log` files remain
local because the repository ignores `*.log`.

Reproduce the candidate workload with:

```bash
python benchmarks/measure_baseline.py --runs 5 \
  --output benchmarks/laptop-2026-12-08-obstacle-impact/candidate-one-dynamic \
  --launch-arg static_obstacle_count:=1 \
  --launch-arg dynamic_obstacle_count:=1 \
  --launch-arg randomize_dynamic_start:=false \
  --expect-model dynamic_obstacle_0
```

The runner adds `rviz:=false headless:=true road_render_mode:=legacy
entity_spawn_mode:=legacy` to every run and records the complete argument list.
The comparable baseline run set used the same runner without extra launch
arguments or an extra expected model.

### Obstacle-count matrix: 8 December 2026

To compare simple scene configurations, four five-run groups were measured on
the same runtime-investigation source and laptop. Every run used headless Gazebo,
`rviz:=false`, `road_render_mode:=legacy`, `entity_spawn_mode:=legacy`, and
`randomize_dynamic_start:=false`. Thus neither the road cache nor service-spawn
optimization was active, and dynamic placements and pause schedules were
repeatable. Static count is the total number of non-parking static obstacles;
the authored road obstacle counts toward it, while the parking-space box is
always retained. The control case (`0/0`) therefore has the parking box only.

All 20 trials succeeded and verified the expected scene entities. Values are
medians and min–max ranges for five runs per configuration. Percentage changes
are relative to the `0 static / 0 dynamic` control.

| Static / dynamic | Models | ROS ready (s) | Scene ready (s) | Window RTF | Window RTF change |
|---|---:|---:|---:|---:|---:|
| 0 / 0 | 12 | 3.660 (2.758–3.695) | 13.558 (12.603–15.160) | 0.99787 (0.98438–0.99881) | reference |
| 0 / 1 | 13 | 2.802 (2.767–3.650) | 14.128 (14.065–15.266) | 0.99793 (0.99752–0.99840) | +0.01% |
| 1 / 1 | 14 | 2.808 (2.758–3.653) | 15.542 (14.081–15.777) | 0.99791 (0.99716–0.99862) | +0.00% |
| 2 / 2 | 16 | 3.648 (2.841–4.069) | 16.222 (14.605–16.234) | 0.99777 (0.99716–0.99841) | -0.01% |

In this sample, adding obstacles increased verified scene-ready time as scene
size grew, while steady-state RTF remained effectively unchanged. The ROS-ready
medians are noisy and non-monotonic; they do not establish that adding obstacles
improves readiness. Treat these as measurements for this specific headless,
legacy-spawn workload, not as evidence about the default optimized launch path
or visual-motion correctness.

Raw per-run JSON, including the complete RTF samples and launch arguments:

- [`0 static / 0 dynamic`](benchmarks/laptop-2026-12-08-obstacle-impact/config-matrix/00-static-00-dynamic/run-1.json)
- [`0 static / 1 dynamic`](benchmarks/laptop-2026-12-08-obstacle-impact/config-matrix/00-static-01-dynamic/run-1.json)
- [`1 static / 1 dynamic`](benchmarks/laptop-2026-12-08-obstacle-impact/config-matrix/01-static-01-dynamic/run-1.json)
- [`2 static / 2 dynamic`](benchmarks/laptop-2026-12-08-obstacle-impact/config-matrix/02-static-02-dynamic/run-1.json)

## Next experiments

1. Compare the cache and spawn client against the pre-branch revision with
   both cold and warm starts. Verify every scene entity and road texture.
2. Investigate image conversion and transport at the current resolution and
   rate, including lazy/on-demand bridging or compression where supported.
   Preserve camera topics and perception behavior when consumers are active.
3. Measure the complete downstream workload, including processing latency and
   perception quality. Confirm timestamp propagation before using message
   headers to calculate latency.
4. Compare GUI and physics costs separately. Do not change the physics step
   without validating simulation fidelity; test lower camera resolution or
   frame rate only as an explicit quality/performance trade-off.
