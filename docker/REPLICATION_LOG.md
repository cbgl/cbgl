---
venue: IROS
year: 2024
repo: li9i__cbgl
url: https://github.com/li9i/cbgl
commit: b1c01c0
paper: "CBGL: Fast Monte Carlo Passive Global Localisation of 2D LIDAR Sensor"
languages: C++, Python
ros: ROS 2 Lyrical
upstream_docker: "docker/Dockerfile + docker-compose.yml, context holds cbgl and fsm-localisation side by side; needs BuildKit (under the legacy builder colcon stops with PermissionError 'log'); not built in full here"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/willow_demo.py, docker/demo/run_tests.sh
base_image: ros:lyrical-ros-base (sha256:2c189bf7...)
gpu_required: "no"
data: downloaded Willow Garage occupancy grid willow-full-0.05.pgm from ROS navigation_tutorials (1.1 MB); scans simulated
demo: CBGL node (map_file) localises 360-ray simulated scans (rmax 10 m, noise sd 0.05 m, dl = 3e4/free area) from random free poses in the Willow Garage map, one service call per pose; PASS if >= 90 % within 0.5 m
run_command: docker build --progress=plain -f docker/Dockerfile.demo -t osrr/li9i__cbgl:demo . && docker run --rm --name osrr_cbgl osrr/li9i__cbgl:demo
result: partial
result_detail: "Willow Garage map, paper Sec. V-B sensor set-up, random poses: run 1 (seed 1) 30/30 within 0.5 m, mean err 0.007 m / 0.0012 rad, 1.22 s per call; run 2 (seed 2) 97/100 (3 outliers 2.1, 14.9, 17.2 m), inlier mean 0.014 m / 0.0019 rad, 1.21 s; colcon test 730 tests, 0 failures, 48 skipped; paper's CSAL data and its 16 Willow poses not public, no tabulated Willow numbers"
fixes: standalone Dockerfile.demo cloning fsm-localisation at a pinned commit (upstream context needs both repos side by side); dropped upstream's unpinned ros2-apt-source download via GitHub API (base image already has packages.ros.org); MAKEFLAGS=-j3 and colcon --parallel-workers 1; demo driver (map YAML for the navigation_stage PGM, static TF base_footprint->laser, own ray caster, tf_broadcast false)
image_size: 1.37 GB
build_minutes: 6
work_minutes: 40
date: "2026-12-21"
---

## Summary

CBGL localises a 2D lidar in an occupancy grid from one scan: hypotheses dispersed over free space are ranked by the CAER metric against the measured scan, the best `k` are refined by scan-to-map-scan matching, and the best refined pose is returned. The repository's default branch is now a ROS 2 Lyrical rewrite (`cbgl_global_localisation`, C++23, single commit dated 2026-11-27) that takes its matcher and ray caster from the separate package `fsm_localisation`. I built both packages in Docker (ROS 2 Lyrical on Ubuntu 26.04), ran both packages' test suites (730 tests, 0 failures), and wrote a headless demo that copies the paper's WILLOWGARAGE set-up (Sec. V-B) on the public Willow Garage map of ROS `navigation_stage`: 360 rays, maximum range 10 m, range noise N(0, 0.05²), `dl` = 3e4 / free area. Over random free poses, CBGL put 30/30 (seed 1) and 97/100 (seed 2) of its answers within the paper's 0.5 m threshold, with millimetre-level error on the inliers and about 1.2 s per call on 3 CPUs. The result is **partial**: the paper's real dataset (CSAL, Table I) and its 16 Willow poses are not public, its Willow results exist only as plots (Fig. 8), my poses are random rather than chosen to be hard, and the code is a 2026 rewrite, not the ROS 1 code the paper used.

## Repository

- `cbgl/` ROS 2 package `cbgl_global_localisation`: core (`src/cbgl/cbgl.cpp`), free space and dispersal (`free_space.cpp`), map file reader (`map_file.cpp`), node (`cbgl_interface.cpp`), gtests and launch tests on pillar-room fixtures (`cbgl/test/`).
- `docker/Dockerfile` + `docker-compose.yml` (upstream): `FROM ros:lyrical-ros-base`, build context `../..` holding `cbgl/` and `fsm-localisation/`.
- Dependency: https://github.com/fourier-scan-matcher/fsm-localisation (used at commit `0587781`, 2026-12-06).
- Branch `kinetic-devel` keeps the ROS 1 package used for the paper. It was not built here.
- No datasets are bundled. The README links the paper, slides and videos only.

## Steps

1. **Paper.** I downloaded arXiv 2307.14247 and extracted the text. Experiments: (A) real CSAL data, 6669 scans, PLICP refinement, Table I: CBGL position error 0.041 ± 0.045 m, orientation error 0.011 ± 0.019 rad, 1.61 ± 0.06 s, 99.1 % within 0.5 m. The data is not public. (B) Simulations in WAREHOUSE and WILLOWGARAGE, 16 poses × 100 attempts each, 360 rays, rmax 10 m, noise N(0, 0.05²), refinement x1 (FSM), `dl` = 3e4 / free area. Results are shown only as distributions (Fig. 8a) and per-pose inlier bars (Fig. 8b), with no table. (C) 45402 environments generated from the Freiburg datasets with the procedure of [26]. Not attempted.
2. **Target and pass criterion**, written into this log before the first run: Willow Garage map, the (B) sensor set-up, `da` 32, `top_k_caers` 10, refinement `fsm`; PASS if at least 90 % of answers are within δl = 0.5 m of the true position over 30 random free poses. The criterion did not change afterwards.
3. **Upstream Dockerfile.** I put a context together (`cbgl/` + `fsm-localisation/`). I built with the legacy builder and a CPU limit, because BuildKit cannot cap the CPUs. All steps up to `colcon build` succeeded, then it failed with `PermissionError: [Errno 13] Permission denied: 'log'`: under the legacy builder, the parent folders that `COPY --chown` creates (`ros2_ws`, `ros2_ws/src`) belong to root. A 4-line BuildKit test (busybox) showed that BuildKit gives those parent folders to the `--chown` user, so the upstream recipe should work under `docker compose build` as documented. I did not rerun it in full under BuildKit, because there colcon would use all host CPUs, over the 3-job limit I had to keep.
4. **`docker/Dockerfile.demo`** (standalone, BuildKit) repeats the upstream steps: `rosdep install` and `colcon build --packages-up-to cbgl_global_localisation`. It differs in four ways: it clones `fsm-localisation` at a pinned commit, so the build context is this repository alone; it sets `MAKEFLAGS=-j3` and `--parallel-workers 1`; it skips upstream's download of `ros2-apt-source` through the GitHub API (the base image already points at packages.ros.org); and it downloads the Willow map with a sha256 check and writes its YAML (0.05 m, origin 0). The build succeeded: `fsm_localisation` 2 min 5 s, `cbgl_global_localisation` 1 min 24 s. The only warnings are tf2_ros header deprecations. Non-root `USER cbgl`.
5. **Demo driver** `docker/demo/willow_demo.py` (rclpy):
   - It starts `cbgl_interface_node` with the shipped `params.yaml`, plus an overlay: `map_topic: ""`, `map_file`, `tf_broadcast: false`, `dl` = 3e4 / free area = 21.846 m⁻², `num_threads: 3`.
   - It publishes a static identity transform `base_footprint -> laser`.
   - For each pose, it casts a 360-ray scan with its own NumPy ray marcher (rays stop at occupied or unknown cells, as in CBGL), adds N(0, 0.05²) noise and clips to [0, 10] m. It then publishes the scan, calls `/cbgl/global_localisation` and reads `/initialpose`, checking that the stamp matches the scan.
   - Poses: uniform over free cells at least 0.30 m from any non-free cell; uniform heading.
   - First attempt: `python3 -I` dropped PYTHONPATH (`No module named 'geometry_msgs'`). Switched to `python3 -P`.
   - The node's free-cell count agrees with the driver's: `549308 of them free` (node log) × 0.0025 = 1373.3 m² (driver). 30000 positions × 32 orientations = 960000 candidates per call.
6. **Run 1** (seed 1, 30 poses) and **run 2** (seed 2, 100 poses): see Result.
7. **Package tests** (`run_tests.sh`, `colcon test`, ctest -j1): `Summary: 730 tests, 0 errors, 0 failures, 48 skipped`.

## Result

Run 1 (default `docker run`):

```
[demo] map /opt/cbgl_demo/willow-full-0.05.yaml: 1165x945 cells at 0.05 m, free area 1373.3 m^2, dl = 3e4 / area = 21.846 per m^2
[demo] pose   0: truth ( 22.498,  20.557, +2.819)  estimate ( 22.488,  20.556, +2.820)  err 0.010 m 0.0013 rad  1.46 s  | localised in 1451 ms: 960000 candidates scored, 10 survivors handed to the matcher, 0 of them refused
...
[demo] 30 poses, seed 1, 360 rays, rmax 10.0 m, noise sd 0.05 m; results in /out
[demo] inliers (position error < 0.5 m): 30/30 = 1.000
[demo] inlier position error mean 0.007 m, median 0.006 m; orientation error mean 0.0012 rad, median 0.0009 rad
[demo] all answers: position error mean 0.007 m; orientation error mean 0.0012 rad
[demo] service call time mean 1.22 s, median 1.21 s, max 1.46 s
[demo] RESULT: PASS (inlier fraction 1.000, criterion >= 0.9)
```

Run 2 (`-e SEED=2 -e NUM_POSES=100`):

```
[demo] inliers (position error < 0.5 m): 97/100 = 0.970
[demo] inlier position error mean 0.014 m, median 0.005 m; orientation error mean 0.0019 rad, median 0.0010 rad
[demo] all answers: position error mean 0.355 m; orientation error mean 0.0190 rad
[demo] service call time mean 1.21 s, median 1.21 s, max 1.45 s
[demo] RESULT: PASS (inlier fraction 0.970, criterion >= 0.9)
```

Outliers in run 2: pose 71, 17.156 m (answer in another room, 1.52 rad off); pose 33, 14.871 m; pose 35, 2.068 m (a 2 m shift along x, heading correct). The worst inlier was 0.451 m (pose 56).

| Quantity | Paper | Ours |
| --- | --- | --- |
| Within 0.5 m, WILLOWGARAGE (Fig. 8b) | per-pose bars only, 16 poses chosen to be hard, ×100 attempts | 30/30 (run 1), 97/100 (run 2), random poses |
| Within 0.5 m, CSAL real data (Fig. 6/7) | 99.1 % | not run (data not public) |
| Position error, mean (Table I, CSAL) | 0.041 m | 0.007 m (run 1, all); 0.014 m (run 2, inliers), 0.355 m (run 2, all) |
| Orientation error, mean (Table I, CSAL) | 0.011 rad | 0.0012 rad (run 1); 0.0019 rad (run 2, inliers) |
| Execution time (Table I, CSAL, PLICP) | 1.61 ± 0.06 s | 1.22 ± 0.05 s (run 1), 1.21 ± 0.04 s (run 2), Willow, FSM, 3 CPUs |

The Table I rows come from a different environment, sensor and refiner, so they show the scale only; they are not a like-for-like comparison.

Package tests: `fsm_localisation` and `cbgl_global_localisation` passed, `Summary: 730 tests, 0 errors, 0 failures, 48 skipped`, `[tests] RESULT: PASS`.

## How to reproduce

```sh
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/li9i__cbgl.git
cd li9i__cbgl
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/li9i__cbgl:demo .
# demo (30 random poses, seed 1); results CSV and node log go to <out>
docker run --rm -e OUTPUT_DIR=/out -v <out>:/out --name osrr_cbgl osrr/li9i__cbgl:demo
# second run
docker run --rm -e SEED=2 -e NUM_POSES=100 --name osrr_cbgl osrr/li9i__cbgl:demo
# package tests
docker run --rm --name osrr_cbgl osrr/li9i__cbgl:demo /opt/cbgl_demo/run_tests.sh
```

`<out>` must be writable by the container user (uid 1000 or `chmod 777`). Upstream's own route: clone `cbgl` and `fsm-localisation` side by side, then `cd cbgl/docker && docker compose build` (BuildKit).

## Limitations / notes

- **Not the paper's code.** The default branch is a 2026 ROS 2 rewrite. The paper used the ROS 1 Kinetic package (branch `kinetic-devel`), which was not built. The rewrite refines with FSM (x1), as the paper does in Sec. V-B; it does not carry PLICP/CSM, which the paper used for the CSAL experiment (README, "Refinement").
- **Data.** CSAL (Table I, Figs. 5–7) is not public. The paper's WILLOWGARAGE map and its 16 poses are not published. I used the ROS `navigation_stage` Willow Garage map (`willow-full-0.05.pgm`, navigation_tutorials commit `115e46e`). Is it the same map as the paper's? Not confirmed. Its free area is 1373 m², so the paper's density rule gives `dl` = 21.85 m⁻².
- **Poses.** Mine are random free poses at least 0.30 m from obstacles. The paper placed its sensor on purpose where the surroundings repeat, so its Willow test is harder, and my inlier fractions are not comparable with Fig. 8b bar by bar.
- **Scans** come from my own NumPy ray caster on the same grid that CBGL localises in, with unknown cells blocking rays. There is no map-to-world mismatch beyond Gaussian range noise, and no-return rays are reported as `range_max`.
- **Seeds.** CBGL ran with the shipped `rng_seed: 0` (hardware entropy), so the dispersal differs between runs even with the same driver seed.
- **Timing** is on 3 CPUs with `num_threads: 3`. The first call includes the per-map preparation (1.46 s vs 1.2 s later).
- **Build.** Upstream `docker/Dockerfile` needs BuildKit, which its documented route (`docker compose build`) uses: under the legacy builder `colcon build` stops on folder ownership. It was not run in full under BuildKit here, because colcon's job count cannot be capped without editing it. `fsm_localisation` builds with `-Ofast -ffast-math` by default.
- Every run used `--cpus=3`, at most 3 build jobs (`MAKEFLAGS=-j3`, `--parallel-workers 1`) and `-e NVIDIA_VISIBLE_DEVICES=void` (CPU only; no GPU path exists or is needed).

## Reviewer note (2026-12-21)

Checked: the run 1 log prints `RESULT: PASS (inlier fraction 1.000, criterion >= 0.9)`, inlier mean 0.007 m / 0.0012 rad, 1.22 s per call; the run 2 log prints `RESULT: PASS (inlier fraction 0.970 …)`, inlier mean 0.014 m / 0.0019 rad (all answers 0.355 m because of the 3 outliers); the test log ends `730 tests, 0 errors, 0 failures, 48 skipped`.

The result stays `partial`: the localiser works on the public Willow Garage map, but with synthetic scans from our own ray caster on the same grid and random poses instead of the paper's 16 hand-placed ones, the paper's CSAL data are not public, and the paper's Willow results are only plots. The tested code is the current ROS 2 rewrite on `lyrical-devel`, not the ROS 1 `kinetic-devel` code the paper used.
