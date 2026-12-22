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
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/willow_demo.py, docker/demo/run_tests.sh, docker/demo/run_paper_poses.sh, docker/demo/paper_poses_demo.py, docker/demo/run_csal.sh, docker/demo/csal_data.py, docker/demo/csal_demo.py, docker/demo/csal_eval.py, docker/Dockerfile.kinetic, docker/demo/run_csal_ros1.sh, docker/demo/csal_ros1.py
base_image: ros:lyrical-ros-base (sha256:2c189bf7...)
gpu_required: "no"
data: "downloaded: the author's WILLOWGARAGE and WAREHOUSE maps with the 16 poses of Sec. V-B (zip, 0.8 MB, shared 2026-12-21), and the ROS navigation_tutorials map willow-full-0.05.pgm (1.1 MB) for the default demo; scans simulated; for CSAL the author's recording rb1.bag with real scans (218 MB, Zenodo, doi:10.5281/zenodo.25522842, CC BY 4.0) with the map and 6669 true poses of the zip"
demo: CBGL node (map_file) localises 360-ray simulated scans (rmax 10 m, noise sd 0.05 m, dl = 3e4/free area) from random free poses in the Willow Garage map, one service call per pose; PASS if >= 90 % within 0.5 m
run_command: docker build -f docker/Dockerfile.demo -t osrr/li9i__cbgl:demo . && docker run --rm osrr/li9i__cbgl:demo
result: partial
result_detail: "Table I (CSAL, 6669 real scans, second follow-up): PASS with the ROS 2 rewrite (FSM, not the paper's code): 6645/6669 = 99.6 % within 0.5 m (paper 99.1 %), over those 0.034 +- 0.021 m and 0.012 +- 0.038 rad (paper 0.041 +- 0.045 m, 0.011 +- 0.019 rad), 0.66 s per call; narrow PASS with the ROS 1 code of May 2024 (PLICP, closest to the paper): 6571/6669 = 98.5 %, 0.039 +- 0.030 m, 0.0162 +- 0.114 rad (limit 0.0165; 9 answers turned by pi), 2.07 s. First follow-up with the author's maps and 16 poses (Sec. V-B, 100 attempts per pose, ROS 2 rewrite): FAIL against our criterion of +-5 points around Fig. 8b in each environment; WILLOWGARAGE 975/1000 = 97.5 % within 0.5 m (paper 90.6 %, +6.9 points, i.e. better), WAREHOUSE 600/600 = 100 % (paper 98.0 %, within the margin); median error 0.005 m / 0.004 m, 1.20 s / 4.37 s per call. Earlier, random poses on the ROS navigation_stage Willow map: 30/30 and 97/100 within 0.5 m; colcon test 730 tests, 0 failures, 48 skipped"
fixes: standalone Dockerfile.demo cloning fsm-localisation at a pinned commit (upstream context needs both repos side by side); dropped upstream's unpinned ros2-apt-source download via GitHub API (base image already has packages.ros.org); MAKEFLAGS=-j3 and colcon --parallel-workers 1; demo driver (map YAML for the navigation_stage PGM, static TF base_footprint->laser, own ray caster, tf_broadcast false); ROS 1 bag read with the Python package rosbags; true poses are robot poses although the README calls them sensor poses, so the recorded sensor placement (0.21 m ahead, upside down) is published; ROS 1 code built with catkin_make_isolated (CMAKE_SOURCE_DIR)
image_size: 1.44 GB (ROS 1 image 2.09 GB)
build_minutes: 6
work_minutes: 115
date: "2026-12-22"
---

## Summary

CBGL localises a 2D lidar in an occupancy grid from one scan: hypotheses dispersed over free space are ranked by the CAER metric against the measured scan, the best `k` are refined by scan-to-map-scan matching, and the best refined pose is returned. The default branch is a ROS 2 Lyrical rewrite (`cbgl_global_localisation`, C++23) that takes its matcher and ray caster from the separate package `fsm_localisation`. Both packages build in Docker and their tests pass (730 tests, 0 failures). Three experiments were run:

1. **Default demo**: random poses in the public Willow Garage map of ROS `navigation_stage`, simulated scans. 30/30 and 97/100 answers within 0.5 m.
2. **Sec. V-B with the author's maps and 16 poses** (first follow-up), simulated scans, ROS 2 code: 97.5 % of 1000 answers within 0.5 m in WILLOWGARAGE (paper 90.6 %) and 100 % of 600 in WAREHOUSE (paper 98.0 %). WILLOWGARAGE is outside our margin of 5 points, on the better side.
3. **Table I on the author's recording of 6669 real scans** (second follow-up): 98.5 % within 0.5 m with the ROS 1 code and 99.6 % with the ROS 2 code (paper 99.1 %), with mean position errors of 0.039 m and 0.034 m (paper 0.041 m). Both meet the criterion, the ROS 1 code narrowly.

The result is **partial**, because experiment 2 does not reproduce Fig. 8b within the margin.

## Repository

- `cbgl/` ROS 2 package `cbgl_global_localisation`: core (`src/cbgl/cbgl.cpp`), free space and dispersal (`free_space.cpp`), map file reader (`map_file.cpp`), node (`cbgl_interface.cpp`), gtests and launch tests on pillar-room fixtures (`cbgl/test/`).
- `docker/Dockerfile` + `docker-compose.yml` (upstream): `FROM ros:lyrical-ros-base`, build context `../..` holding `cbgl/` and `fsm-localisation/`.
- Dependency: https://github.com/fourier-scan-matcher/fsm-localisation (used at commit `0587781`, 2026-12-06).
- Branch `kinetic-devel` keeps the ROS 1 package used for the paper. Its commit `fb9dab1` was built for the second follow-up.
- No datasets are bundled. The README links the paper, slides and videos only.

## Steps

1. **Paper.** I downloaded arXiv 2307.14247 and extracted the text. Experiments: (A) real CSAL data, 6669 scans, PLICP refinement, Table I: CBGL position error 0.041 ± 0.045 m, orientation error 0.011 ± 0.019 rad, 1.61 ± 0.06 s, 99.1 % within 0.5 m. The data was not public then; the map and true poses are since 2026-12-21, the scans since 2026-12-22 (second follow-up). (B) Simulations in WAREHOUSE (6 poses) and WILLOWGARAGE (10 poses), 16 poses in all × 100 attempts per pose, 360 rays, rmax 10 m, noise N(0, 0.05²), refinement x1 (FSM), `dl` = 3e4 / free area. Results are shown only as distributions (Fig. 8a) and per-pose inlier bars (Fig. 8b), with no table. (C) 45402 environments generated from the Freiburg datasets with the procedure of [26]. Not attempted.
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

The paper has no numbers for this map and these poses. The comparisons with Fig. 8b and Table I are in the two follow-ups.

Package tests: `fsm_localisation` and `cbgl_global_localisation` passed, `Summary: 730 tests, 0 errors, 0 failures, 48 skipped`, `[tests] RESULT: PASS`.

## How to reproduce

```sh
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/li9i__cbgl.git
cd li9i__cbgl
docker build -f docker/Dockerfile.demo -t osrr/li9i__cbgl:demo .
# demo (30 random poses, seed 1); results CSV and node log go to <out>
docker run --rm -e OUTPUT_DIR=/out -v <out>:/out osrr/li9i__cbgl:demo
# second run
docker run --rm -e SEED=2 -e NUM_POSES=100 osrr/li9i__cbgl:demo
# package tests
docker run --rm osrr/li9i__cbgl:demo /opt/cbgl_demo/run_tests.sh
# Sec. V-B: the 16 poses on the author's maps, 100 attempts per pose (about 70 min; ATTEMPTS=5 for a quick look)
docker run --rm -e OUTPUT_DIR=/out -v <out>:/out osrr/li9i__cbgl:demo /opt/cbgl_demo/run_paper_poses.sh
# Table I, ROS 2: downloads the recording, runs all scans (about 80 min; EVERY=100 for a quick look), evaluates
docker run --rm -e OUTPUT_DIR=/out -v <out>:/out osrr/li9i__cbgl:demo /opt/cbgl_demo/run_csal.sh
# Table I, ROS 1, on the data prepared by the previous command (about 90 min; continues if it was interrupted)
docker build -f docker/Dockerfile.kinetic -t osrr/li9i__cbgl:kinetic docker
docker run --rm --init -e OUTPUT_DIR=/out -v <out>:/out osrr/li9i__cbgl:kinetic
docker run --rm -v <out>:/out osrr/li9i__cbgl:demo python3 -P /opt/cbgl_demo/csal_eval.py /out/answers_ros1.csv
```

`<out>` must be writable by the container user (uid 1000 or `chmod 777`). Our runs were limited to 3 CPUs and used no GPU. Upstream's own route: clone `cbgl` and `fsm-localisation` side by side, then `cd cbgl/docker && docker compose build` (BuildKit).

## Limitations / notes

- **Not the paper's code.** The default branch is a 2026 ROS 2 rewrite. The paper used the ROS 1 package (branch `kinetic-devel`), which was built only for the second follow-up. The rewrite refines with FSM (x1), as the paper does in Sec. V-B; it does not carry PLICP/CSM, which the paper used for the CSAL experiment (README, "Refinement").
- **Map and poses of the default demo.** It uses the ROS `navigation_stage` map (`willow-full-0.05.pgm`, navigation_tutorials commit `115e46e`), which is **not** the paper's map (free area 1373 m² against 2016 m²), and random free poses at least 0.30 m from obstacles, so runs 1 and 2 are not comparable with Fig. 8b.
- **Scans** come from my own NumPy ray caster on the same grid that CBGL localises in, with unknown cells blocking rays. There is no map-to-world mismatch beyond Gaussian range noise, and no-return rays are reported as `range_max`.
- **Seeds.** CBGL ran with the shipped `rng_seed: 0` (hardware entropy), so the dispersal differs between runs even with the same driver seed.
- **Timing** is on 3 CPUs with `num_threads: 3`. The first call includes the per-map preparation (1.46 s vs 1.2 s later).
- **Build.** `fsm_localisation` builds with `-Ofast -ffast-math` by default.

## Reviewer note (2026-12-21)

Checked against the run logs: run 1 (30/30, inlier mean 0.007 m / 0.0012 rad, 1.22 s per call), run 2 (97/100, inlier mean 0.014 m / 0.0019 rad, 0.355 m over all answers because of the 3 outliers) and the package tests (730 tests, 0 errors, 0 failures, 48 skipped). The result was `partial`: synthetic scans, random poses, and the ROS 2 rewrite instead of the ROS 1 code of the paper.

## First follow-up: the author's maps and 16 poses (2026-12-21)

### Pass criterion (written before the first run)

- **Reference.** The CBGL (green) bars of Fig. 8b, taken from the vector graphics of `paper.pdf` (`pdftocairo -svg`, bar height / height of a full bar). WAREHOUSE a, b, c, d, f, g = 100, 98, 100, 100, 90, 100 %, mean 98.0 %. WILLOWGARAGE a–j = 100, 96, 100, 100, 100, 79, 100, 61, 70, 100 %, mean 90.6 %. Every height falls within 0.1 percentage points of a whole number, as it must with 100 attempts per pose, so the reading error is well below 1 point.
- **Set-up.** The author's maps and poses, 360 rays, rmax 10 m, noise N(0, 0.05²) on every ray, `dl` = 3e4 / free area of each map, `da` 32, `top_k_caers` 10, `fsm` refinement, 100 attempts per pose with fresh noise. If the first poses show that 1600 attempts do not fit in about 90 minutes, 50 attempts per pose.
- **PASS** if, in each of the two environments, the share of answers within 0.5 m over all poses is within ±5 percentage points of the Fig. 8b mean. The margin is two-sided: a share that is more than 5 points *better* than the paper's is also a FAIL, because the question is whether the figure is reproduced.
- **Why 5 points.** With 100 attempts per pose, the binomial standard error of the difference between two such experiments is about 1.1 points (WILLOWGARAGE) and 0.8 points (WAREHOUSE), so chance alone stays within about 3.5 points (3 standard errors). The rest is allowance for the different code (the 2026 ROS 2 rewrite) and scan simulator.
- **Information only, not part of the criterion:** per-pose shares (letters paired with pose numbers in listed order, an assumption), error and time distributions against Fig. 8a, and, if time permits, a second run with no noise on rays that meet nothing within 10 m.

### Steps

1. **Data.** `docker/Dockerfile.demo` now downloads the author's zip (https://github.com/user-attachments/files/36670376/cbgl_maps_and_poses.zip) with a sha256 check (`23f35d51…`) and unpacks it in the image. The data are not in the repository. The default demo is unchanged and still passes: 30/30, mean 0.006 m, 1.26 s per call.
2. **Script.** `docker/demo/paper_poses_demo.py` (started by `run_paper_poses.sh`) reuses the ray caster and ROS driver of `willow_demo.py`. It casts one clean scan per pose, adds fresh noise for every attempt, and calls the service once per attempt.
3. **Smoke run**, 2 attempts per pose, seed 99: all 32 answers were within 0.5 m, and calls took about 1.2 s (WILLOWGARAGE) and 4.1 s (WAREHOUSE). The 0.01 m map works with the ray caster, and 100 attempts per pose fit in the planned time.
4. **Full run**, 100 attempts per pose, seed 1: 1600 answers, no retries, no missing answers.
5. **Not run:** the optional second run without noise on rays that meet nothing. It could not explain the result: all 25 outliers are at poses 1, 8, 9 and 10, where every ray meets a wall, so the setting changes nothing there.

### Result

```
[paper] willowgarage: inlier share 0.9750, Fig. 8b 0.9060, difference +0.0690 (outside +-0.05)
[paper] warehouse: inlier share 1.0000, Fig. 8b 0.9800, difference +0.0200 (within +-0.05)
[paper] RESULT: FAIL (inlier share within +-0.05 of Fig. 8b in each of: willowgarage, warehouse)
```

**FAIL** by the criterion above: WILLOWGARAGE is 6.9 points *better* than the figure. The criterion was not changed.

Answers within 0.5 m, out of 100 attempts per pose. Letters are paired with pose numbers in listed order (an assumption); p is a two-sided Fisher test, not corrected for 16 comparisons.

| Pose | Fig. 8b | Ours | p | Median error, ours | Mean call time |
| --- | --- | --- | --- | --- | --- |
| WILLOWGARAGE 1 (a) | 100 | 99 | 1 | 0.005 m / 0.0016 rad | 1.16 s |
| 2 (b) | 96 | 100 | 0.12 | 0.005 m / 0.0011 rad | 1.18 s |
| 3 (c) | 100 | 100 | 1 | 0.005 m / 0.0007 rad | 1.15 s |
| 4 (d) | 100 | 100 | 1 | 0.005 m / 0.0021 rad | 1.16 s |
| 5 (e) | 100 | 100 | 1 | 0.005 m / 0.0013 rad | 1.20 s |
| 6 (f) | 79 | 100 | 3e-7 | 0.004 m / 0.0005 rad | 1.23 s |
| 7 (g) | 100 | 100 | 1 | 0.008 m / 0.0005 rad | 1.21 s |
| 8 (h) | 61 | 90 | 2e-6 | 0.004 m / 0.0047 rad | 1.18 s |
| 9 (i) | 70 | 97 | 2e-7 | 0.005 m / 0.0019 rad | 1.18 s |
| 10 (j) | 100 | 89 | 7e-4 | 0.005 m / 0.0011 rad | 1.36 s |
| **all 10** | **90.6 %** | **97.5 %** | 4e-11 | 0.005 m / 0.0012 rad | 1.20 s |
| WAREHOUSE 1 (a) | 100 | 100 | 1 | 0.003 m / 0.0004 rad | 5.32 s |
| 2 (b) | 98 | 100 | 0.5 | 0.004 m / 0.0005 rad | 4.04 s |
| 3 (c) | 100 | 100 | 1 | 0.006 m / 0.0007 rad | 4.33 s |
| 4 (d) | 100 | 100 | 1 | 0.006 m / 0.0009 rad | 4.20 s |
| 5 (f) | 90 | 100 | 0.002 | 0.003 m / 0.0003 rad | 4.18 s |
| 6 (g) | 100 | 100 | 1 | 0.006 m / 0.0007 rad | 4.18 s |
| **all 6** | **98.0 %** | **100 %** | 5e-4 | 0.004 m / 0.0006 rad | 4.37 s |

Distributions over all attempts, outliers included, against the CBGL boxes of Fig. 8a (also read from the vector graphics; log axes, reading error about 2 %; dots taken as means):

| Quantity | WILLOWGARAGE, paper | WILLOWGARAGE, ours | WAREHOUSE, paper | WAREHOUSE, ours |
| --- | --- | --- | --- | --- |
| Position error, median (q1–q3) [m] | 0.141 (0.115–0.262) | 0.0050 (0.0031–0.0075) | 0.036 (0.029–0.041) | 0.0042 (0.0026–0.0065) |
| Position error, mean [m] | 0.72 | 0.187 | 0.109 | 0.0051 |
| Orientation error, median (q1–q3) [rad] | 0.10 (0.061–0.16) | 0.0012 (0.0005–0.0023) | 0.017 (0.006–0.035) | 0.0006 (0.0003–0.0011) |
| Orientation error, mean [rad] | 0.20 | 0.049 | 0.066 | 0.0009 |
| Time, median (q1–q3) [s] | 3.7 (3.1–4.1) | 1.18 (1.16–1.22) | 8.3 (8.1–8.4) | 4.22 (4.08–4.53) |
| Time, mean [s] | 3.6 | 1.20 | 8.0 | 4.37 |

What agrees: CBGL finds almost every pose in WAREHOUSE and most in WILLOWGARAGE; WAREHOUSE takes longer than WILLOWGARAGE at the same number of hypotheses; poses 8 and 9 (h, i) lose attempts to a similar-looking place. What does not: our answers are 9 to 85 times more accurate at the median, poses 6, 8 and 9 do much better than the bars, and pose 10 does worse (89 against 100).

The 25 outliers are not scattered. Eleven of the 13 at poses 8 and 9 are near (64.9, 41.9), turned by π, and two are about 7.4 m away with the right heading, which is what repeated rooms would give. At pose 10, eight are near (62.6, 37.7), 0.6 m and 0.4 m from poses 8 and 9, and three near (64.3, 41.9).

Possible reasons for the differences, none tested: the 2026 rewrite differs from the paper's code (`kinetic-devel` was not built for this test), and our scans are cast on the very grid that CBGL searches. The author later said that the paper's scans came from Gazebo, which explains at least part of the difference: a Gazebo scan does not match the map exactly. The author expects the rest to come from recent improvements of the code.

### Are these the paper's maps and poses?

- **WAREHOUSE map: yes, on strong evidence.** Fig. 1 draws the map in perspective (Sec. V-B names it: "WAREHOUSE (fig. 1; top)"). With only the four outer corners fitted, 99.6 % of the drawn map's pixels lie within 3 pixels of a projected occupied cell of the author's map, and 100 % the other way round; for a mirrored or rotated map the figures are 53–65 %.
- **WAREHOUSE pose 1: yes, on strong evidence.** The magenta sensor mark in Fig. 1 projects to (9.13, 5.01) m; pose 1 is (9.08, 5.02) m, 0.05 m away, which is about one pixel of the figure. The next nearest pose is 6.9 m away.
- **Counts: consistent.** Fig. 8b has 6 WAREHOUSE bars (a, b, c, d, f, g; there is no e) and 10 WILLOWGARAGE bars (a–j), 16 in all, as in the text and in the files.
- **WILLOWGARAGE map: consistent, not proven.** The paper does not draw it. The free area is 2015.6 m²; the README of `kinetic-devel` gives 2000 m² for the environment in its video (whose link text names Willowgarage) and "under four seconds", which also fits the times in Fig. 8a.
- **WILLOWGARAGE poses: consistent, not proven.** Poses 8 and 9 are only 0.25 m apart, and h and i are neighbouring bars with the two lowest shares (61 and 70 %). The paper says pose i suffers from repeated surroundings, and pose 9 does have such look-alikes here. This also supports pairing letters and numbers in listed order.
- **WAREHOUSE poses 2–6 and all CSAL data:** nothing in the paper that I checked confirms or contradicts them.
- The mismatch with Fig. 8b is not evidence against the data, because the code and the scan simulator differ too.

### Limitations of the follow-up

- The code is the ROS 2 rewrite (`lyrical-devel` b1c01c0 with `fsm-localisation` 0587781), not the paper's. Building `kinetic-devel` and repeating the run is the obvious next test; its README says that it, too, was repaired after the paper.
- Noise is added to every ray and clipped to [0, 10] m, also for rays that meet nothing within 10 m. The paper does not specify this.
- One full run with one noise seed; CBGL itself drew from hardware entropy (`rng_seed: 0`). Times are for 3 CPUs of a shared machine.
- The data are downloaded, not redistributed here. The author released the maps and poses under CC BY 4.0.

### Reviewer note on the first follow-up (2026-12-22)

- Recomputed from the answers: 1600 attempts, 975/1000 and 600/600 within 0.5 m, per-pose counts, medians and means as in the tables. The green bars of Fig. 8b were read again from a rendered page and agree with the values used.
- The run prints `FAIL` because WILLOWGARAGE is 6.9 points better than the figure and the criterion is two-sided. It is not a defect of CBGL, but the figure is not reproduced within the margin, so the result stays `partial`.
- Poses 6, 8 and 9 do better than in the paper and pose 10 does worse. Our scans are cast on the same grid that is searched, which makes the task easier than scans from a separate simulator.

## Second follow-up: CSAL with real scans (2026-12-22)

### Pass criterion (written 2026-12-22, before the first CBGL run on these scans)

- **Reference.** Table I, CBGL row: position error 0.041 ± 0.045 m, orientation error 0.011 ± 0.019 rad, 1.61 ± 0.06 s; text and Fig. 6: 99.1 % of 6669 answers within 0.5 m.
- **Set-up.** The recorded scans of `rb1.bag`, one call per scan, with every 4th ray kept (1073 → 269), as in Sec. V-A; the author's 0.01 m map; `dl` 40, `da` 32, `top_k_caers` 10. The answer (robot pose) is compared with the line of `poses.csv` that belongs to the scan.
- **PASS** needs all three: (1) at least 98.1 % of the answers within 0.5 m (the paper's 99.1 % minus 1 point; a refused or missing answer counts as outside); (2) mean position error of the answers within 0.5 m between 0.021 and 0.061 m; (3) their mean orientation error between 0.0055 and 0.0165 rad (both ± 50 % of Table I).
- **Why the answers within 0.5 m.** Table I does not say whether the outliers are in its means. With 0.9 % of the answers more than 0.5 m off and a mean of 0.041 m, the standard deviation is at least 0.044 m even if every outlier is at exactly 0.5 m and all other answers have the same error. The printed 0.045 m therefore only fits a table without the outliers. This is my inference. The figures over all answers are reported too.
- **Why two-sided.** The scans and the true poses are the same as in the paper, so the errors should be the same too, and much smaller ones would also mean a different experiment.
- **Not in the criterion:** standard deviations, medians and time (another CPU, shared machine).
- **How many scans.** All 6669 if a timing of 20 scans predicts under 4 hours for the run; otherwise every n-th scan with the smallest n that fits, at least 1000 scans.
- **Two codes, judged separately** by this criterion: the ROS 2 rewrite (`lyrical-devel` b1c01c0, FSM refinement), and, if it builds, the ROS 1 code at `fb9dab1` (2024-05-15, a commit of `kinetic-devel`; PLICP refinement), which the author's `doc/upgrading-from-ros1.md` names as the state to compare with the published work.

### Data

- **Recording:** `rb1.bag` by Alexandros Filotheou, "CSAL 2D LIDAR recording for CBGL (IROS 2024)", https://doi.org/10.5281/zenodo.25522842, CC BY 4.0, md5 `4eaa067c…` checked. It was read with the Python package `rosbags` 0.10.9, without ROS 1.
- **Map:** `csal.pgm` of the author's zip (0.01 m, 200.7 m² free). The map in the bag does lack 15661 of its 99424 occupied cells, and has no others.
- **Pairing.** `poses.csv` has no time stamps. Its 6669 lines are the bag's `/amcl_pose` messages from the second one on (median difference 0.02 mm, largest 2.2 mm), and each of those messages carries exactly the stamp of one scan. The first message is older than the first scan.
- **The poses are robot poses, not sensor poses.** The author's README calls them "true sensor poses", but `/amcl_pose` is the pose of `base_footprint`, and the scans agree. The sensor is 0.21 m ahead of it and upside down (`/tf_static`). Rays cast on the map from 100 of the poses, against the recorded ranges (printed by `csal_data.py`):

| `poses.csv` read as | Median difference | Mean | Rays within 0.1 m |
| --- | --- | --- | --- |
| robot poses, sensor 0.21 m ahead | 0.034 m | 0.247 m | 77.2 % |
| sensor poses | 0.195 m | 0.603 m | 28.2 % |

  Without turning the ray order for the upside-down sensor the median is above 0.8 m. Moving the sensor by 3 cm along the robot, turning it by 0.01 rad or taking a scan three places earlier makes the median worse. The mean is large because of rays that differ by metres (glass, furniture, people or edges; I did not look into which).
- The true poses come from the robot's own AMCL, so they have an error of their own.

### Steps

1. `docker/demo/csal_data.py` downloads and checks the bag, pairs and checks the poses, and keeps every 4th ray. `csal_demo.py` gives each scan once to the node, with the recorded placement of the sensor. `csal_eval.py` applies the criterion. `run_csal.sh` runs the three.
2. **Settings:** the shipped `params.yaml` with `dl` 40, the map file, `tf_broadcast: false`, 3 threads, and the topic with the 10 survivors of the sift switched on. The scan keeps its recorded `range_max` of 60 m (the paper says 30 m; no reading is above 21.4 m).
3. **ROS 1 code.** `docker/Dockerfile.kinetic` builds `fb9dab1` on Ubuntu 16.04 with ROS Kinetic in about 3 minutes, unchanged. Settings: shipped files with `dl` 40 and `laser_z_orientation: downwards`, which the source prescribes for the RB-1.
4. **Timing**, 21 scans (every 333rd): 0.61 s per call for ROS 2; 2.1 to 2.3 s for ROS 1, which is single threaded, so three nodes share the scans. Both predict under 2 hours, so all 6669 scans are used for both.

### Result with the ROS 2 rewrite: PASS

**This is not the paper's code.** The paper used the ROS 1 code with PLICP refinement here; the rewrite refines with FSM.

```
[csal] within 0.5 m: 6645/6669 = 0.9964 (paper 0.991)
[csal] RESULT: PASS (share True, position True, orientation True)
```

| Quantity | Paper (CBGL) | ROS 2, answers within 0.5 m | ROS 2, all answers |
| --- | --- | --- | --- |
| Within 0.5 m | 99.1 % | 99.64 % (6645 of 6669) | |
| Position error, mean ± sd | 0.041 ± 0.045 m | 0.034 ± 0.021 m | 0.056 ± 0.416 m |
| Position error, median | - | 0.031 m | 0.031 m |
| Orientation error, mean ± sd | 0.011 ± 0.019 rad | 0.012 ± 0.038 rad | 0.019 ± 0.125 rad |
| Orientation error, median | - | 0.010 rad | 0.010 rad |
| Time per call | 1.61 ± 0.06 s | 0.66 ± 0.10 s (3 threads), all answers | |
| Orientation error below 2π/100 (Fig. 7) | 94.4 % | | 99.2 % |
| Survivors of the sift within 0.5 m (Fig. 7) | 77.2 % | | 83.4 % |

- **Orientation spread.** One answer within 0.5 m is turned by 3.02 rad and accounts for most of the larger standard deviation.
- **Failures.** 24 answers, from 0.5 to 11.2 m off. Laid over Fig. 6 (its frame is turned by about 0.2 rad against the map; fitted to the extent of the trajectory, so approximate), 7 are at the door near (15, 4), 1 at the door near (20, 5), none at the door near (6, 10), and 5 at the right-hand end of the trajectory, near the sources of range noise. The paper marks failures at that end and at the doors too. In 14 of the 24 none of the 10 survivors was near the truth, so the sift lost them, not the refinement. In 3 of the 24 the wrong answer fits the scan better than the true pose.
- **Part of the error may belong to the reference.** On 333 of the good answers, the answer fits the scan better than the "true" pose does in 97 % (mean ray difference, median 0.149 against 0.223 m).

### Result with the ROS 1 code (PLICP): PASS, narrowly

This is the closest version to the paper: ROS 1, PLICP refinement, commit `fb9dab1`.

```
[csal] within 0.5 m: 6571/6669 = 0.9853 (paper 0.991)
[csal] RESULT: PASS (share True, position True, orientation True)
```

| Quantity | Paper (CBGL) | ROS 1, answers within 0.5 m | ROS 1, all answers |
| --- | --- | --- | --- |
| Within 0.5 m | 99.1 % | 98.53 % (6571 of 6669; limit 98.1 %) | |
| Position error, mean ± sd | 0.041 ± 0.045 m | 0.039 ± 0.030 m | 0.114 ± 0.766 m |
| Position error, median | - | 0.035 m | 0.035 m |
| Orientation error, mean ± sd | 0.011 ± 0.019 rad | 0.0162 ± 0.114 rad (limit 0.0165) | 0.037 ± 0.240 rad |
| Orientation error, median | - | 0.009 rad | 0.010 rad |
| Time per call | 1.61 ± 0.06 s | 2.07 ± 0.27 s (the node's own time, 1 thread), all answers | |
| Orientation error below 2π/100 (Fig. 7) | 94.4 % | | 97.7 % |
| Survivors of the sift within 0.5 m (Fig. 7) | 77.2 % | | 83.0 % |

- **The pass is narrow on two of the three limits.** The orientation mean is close to its limit because 9 answers in the right place are turned by about π; without them it is 0.012 ± 0.012 rad. Because of the random hypotheses, another run could fall on the other side of that limit. The share is 0.6 points below the paper's: 98 failures instead of about 60.
- **Failures.** 98 answers, from 0.5 to 15.1 m off. 48 of them lie in the three door areas that Fig. 6 marks in purple (29 near (15, 4), 12 near (6, 10), 7 near (20, 5)), which hold 910 of the 6669 scans; 2 are at the right-hand end. The paper marks failures in the same kind of places. In 83 of the 98 at least one of the 10 survivors was near the truth, so most were lost after the sift, in the refinement or the final choice. In 4 the wrong answer fits the scan better than the true pose.
- **Against the rewrite, on the same scans:** 90 scans fail only with the ROS 1 code, 16 only with the rewrite, 8 with both.
- **The run was interrupted** by a planned shutdown of the machine and resumed from the answers on disk after 3426 scans. Nothing was run twice, and each of the 6669 scans appears exactly once. On the first 3426 scans alone the orientation mean was 0.021 rad, above the limit: all 9 turned answers are in that half. The criterion was for all scans and was not changed.

### Verdict

Table I and the 99.1 % are reproduced within the criterion by both codes, clearly by the rewrite and narrowly by the code closest to the paper. Fig. 8b (first follow-up) is still outside its margin, on the better side, and was tested with the rewrite only.

### Short runs of the final images

Both images were built again without cache from the pull-request branch, and each test was run in a short form. These runs only check that the scripts work; they are not new results.

- Default demo, 30 poses, seed 1: 29/30 within 0.5 m, `PASS`. (Earlier runs with this seed gave 30/30; CBGL draws its hypotheses at random.)
- `run_paper_poses.sh`, 5 attempts per pose: 49/50 within 0.5 m in WILLOWGARAGE and 30/30 in WAREHOUSE. It prints `FAIL` like the full run, because 98.0 % is 7.4 points above the figure.
- CSAL, every 100th scan: 66/67 within 0.5 m with the ROS 2 code and 67/67 with the ROS 1 code. The recording was read from a local copy with the same md5, because the download from Zenodo was very slow at that moment; the download itself was tested earlier.

### Limitations

- ALS, the other row of Table I, was not run. Neither were the other densities of Fig. 5.
- One run, with random hypotheses (`rng_seed: 0`). Times are for 3 CPUs of a shared machine.
- That Table I leaves out the outliers is inferred, not stated by the author.
- `fb9dab1` is from May 2024, after the paper was submitted; its documentation says only that its ray caster is identical to the one of the published experiments.

### Reviewer note on the second follow-up (2026-12-22)

- ROS 1 recomputed from the answers: 6669 different scans, 6571 = 98.53 % within 0.5 m, 0.0386 ± 0.0295 m and 0.0162 ± 0.1140 rad over those; 9 answers are turned by about π, and without them the orientation error is 0.0120 ± 0.0117 rad.
- Table I is reproduced within the criterion by the code closest to the paper (narrowly) and by the current ROS 2 code (clearly), on the author's own recording.
- The result stays `partial`: two experiments were tested against criteria written beforehand, and the second one (Fig. 8b, simulated scans) is outside its margin in WILLOWGARAGE, on the better side. The author says that the scans of the paper came from Gazebo, which ours did not, so that test is not the same experiment. ALS was not run.
