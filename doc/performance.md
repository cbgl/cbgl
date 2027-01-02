# Performance

This page describes what the map costs and what it bounds, and which settings govern execution time. The settings themselves are in [Parameters](../README.md#parameters) in the README.

## What the map costs and what it bounds

The map limits the accuracy, and the algorithm does not. A cast ray stops at a cell, so the search matches against the room as the cells show it. That limit is a fraction of a cell and not a whole cell. `fsm_localisation` measures one correction against a map at about a fifteenth of a cell, at five centimetre cells and at twenty centimetre cells alike. With cells of five centimetres, that is about 3 mm. A coarser map raises the limit, but not to the size of a cell.

A finer map does not draw more hypotheses. `dl` is a density per square metre of free space. The free area is the number of free cells times the square of the cell size. So halving the cell size leaves the number of hypotheses where it was. A finer map costs the memory that the grid takes and the once per map work to prepare the grid. Both grow with the number of cells.

The map also bounds where the search may look. Every hypothesis is drawn on a cell that the map calls free. So a map whose free space is wrong in a corner cannot produce an answer in that corner. A map whose free space is a small part of its extent costs no more to sample than a full one.

## What governs execution time

`size_scan` and `top_k_caers` are the two settings to lower when a run takes too long. In the room where the timings were measured, lowering `size_scan` saved more, most of all on the first call after a map arrives. [The two settings to lower](#the-two-settings-to-lower) gives the figures.

The figures below were measured through the service, in the container. The map was one generated room with about five and a half square metres of free space. The first call after a map arrives does some work once, and every later call reuses that work. So the table gives both. This table and the table of [The two settings to lower](#the-two-settings-to-lower) were measured at `dl: 15.0`, which was the shipped density at the time, and before the node could estimate a covariance. So their times are those of `covariance_source: fixed`. The package now ships `dl: 40.0` and `covariance_source: estimate`. [What the density costs and gains](#what-the-density-costs-and-gains) gives times at those settings.

| Configuration | Threads | Candidates scored | First call | Later calls |
| --- | --- | --- | --- | --- |
| the shipped settings, but `dl: 15.0` and `covariance_source: fixed` | all | 2,656 | 0.35 s | 0.05 s |
| ten times the hypothesis density | one | 26,688 | 0.56 s | 0.21 s |
| ten times the density, fifty times the survivors | one | 26,688 | 5.98 s | 3.19 s |
| ten times the density, one hundred and fifty times the survivors | one | 26,688 | 9.46 s | 8.85 s |

The first row differs from the second in its thread count as well as in its density. So read the three one thread rows against each other. Ten times as many candidates costs a fifth of a second. Fifty times as many survivors costs three seconds. In this small room the refinement takes most of the time, and the sift does not. So here the number of candidates matters much less than how many of them are refined.

On a large map the sift takes most of the time. In a trial on one scan in a large hall, with one thread, the sift took 5.03 s and the refinement 0.17 s at `dl: 15.0`. At `dl: 40.0` they took 13.47 s and 0.16 s. So a lower `dl` shortens a run there.

### The two settings to lower

The table below was measured on 27 November 2026 in the same room, at `dl: 15.0` and with no estimate of the covariance, through the service, in the container, with all threads. The scan covered a full turn with 360 rays. Each row is one first call and 24 later calls, and the later calls give their median. Every one of the 150 calls placed the robot within 2 cm of the truth.

| `size_scan` | `top_k_caers` | First call | Later calls |
| --- | --- | --- | --- |
| `0`, all 360 rays, as shipped | `10`, as shipped | 359 ms | 54.5 ms |
| `180` | `10` | 161 ms | 36 ms |
| `90` | `10` | 44 ms | 23.5 ms |
| `0` | `5` | 326 ms | 30.5 ms |
| `0` | `2` | 356 ms | 28.5 ms |
| `90` | `2` | 37 ms | 8 ms |

Lowering `size_scan` makes the first call after a map arrives quicker, by about eight times at a quarter of the rays. Lowering `top_k_caers` leaves the first call where it was. On later calls, each setting roughly halves the time, and the two together cut it to about a seventh. The rows above refine few survivors. When many survivors are refined, as in the earlier table, the refinement takes most of the time and `top_k_caers` matters most. Whether a lower `size_scan` costs accuracy on a sensor that does not see all the way round is not measured.

### What the density costs and gains

The shipped density went from 15 to 40, because more hypotheses localise more scans. The table below was measured in simulation, on 1200 scans over five maps. The maps go from small rooms to large halls. Half of the scans saw boxes that the map does not show. A scan counts as localised when its answer lies within 0.5 m and 5 degrees of the truth. The interval is the 95 per cent interval of the gain, in percentage points. Each figure is rounded on its own.

| Scans | Number | `dl: 15.0` | `dl: 40.0` | Gain | Interval |
| --- | --- | --- | --- | --- | --- |
| all | 1200 | 78.0 % | 80.6 % | 2.6 | 0.9 to 4.4 |
| without boxes | 600 | 96.7 % | 99.3 % | 2.7 | 0.5 to 5.5 |
| with boxes | 600 | 59.3 % | 61.8 % | 2.5 | 0.3 to 4.8 |
| 360 degree sensor | 400 | 84.0 % | 85.3 % | 1.3 | -1.0 to 3.8 |
| 270 degree sensor | 400 | 78.3 % | 80.0 % | 1.8 | -0.8 to 4.3 |
| 180 degree sensor | 400 | 71.8 % | 76.5 % | 4.8 | 0.8 to 9.0 |

A run at 40 takes longer than a run at 15, and the cost grows with the map. The table below gives the time at 40 over the time at 15.

| Measured on | Threads | Time at 40 over time at 15 |
| --- | --- | --- |
| the same five maps, one simulated scan each | one | 2.2 times, from 1.7 in a small room to 2.6 in a large hall |
| the same five maps, 88 runs of the node on simulated scans | eight | 1.6 times, from 1.1 in a small room to 2.4 in a large hall |
| 667 scans of a real robot, an rb1, with `covariance_source: estimate` | one | 2.0 times, a median of 7.2 s against 3.6 s |

The runs on the simulated scans made no estimate of the covariance. The runs on eight threads shared the machine with other work. The rb1 has a scanner of 1073 rays, and its map has cells of 1 cm. Nobody has measured the ratio with all threads.

### What the metric costs

With `metric: truncated_squares` a run takes longer than with `caer`. How much longer differs between scans and sensors, so no single factor holds for every robot. The table below gives the time with `truncated_squares` over the time with `caer`, both at `dl: 40.0`. Every figure is measured.

| Measured on | Rays | Threads | Mean or sum | Median | Range |
| --- | --- | --- | --- | --- | --- |
| 75 simulated scans without boxes, on five maps | 360 in a turn | one | 1.07 times | | |
| the same 75 scans | 360 in a turn | twenty | 1.12 times | | |
| 8 scans of a real robot, an rb1 | 1073 in a scan | one | 1.30 times | 1.24 times | 1.10 to 1.69 |
| the same 8 scans | 1073 in a scan | twenty | 1.43 times | 1.13 times | 1.04 to 3.06 |

On the rb1 the median run took 4.1 s with `caer` and 5.0 s with `truncated_squares` on one thread. On twenty threads it took 0.95 s and 1.13 s.

The simulated scans ran in a program that calls this package's method outside the node. Each of their two figures is a mean over 15 pairs of a map and a field of view. With twenty threads the time of a single pair is not steady. Two runs of `caer` itself differed there by up to 36 per cent, and by 0.5 per cent on average.

The rb1 scans ran in a program that calls the library, with the covariance estimated, on a machine that did nothing else. Each scan ran twice with each metric, and two such runs differed by at most 3.3 per cent. The figure in the column "Mean or sum" is the sum of all times with one metric over the sum with the other. One scan took 3.5 s on twenty threads with `truncated_squares` and 1.2 s with `caer`, and it raises that sum from 1.16 to 1.43 times. Nobody has looked for the cause. A less clean measurement on 67 rb1 scans, on one thread each, gave 1.44 times in sum. Those scans ran eight at a time, one metric after the other, with other work on the machine.

### Scope of these figures

The two tables of the small room, which give the first call and the later calls, come from that one room and from nothing larger. The number of hypotheses grows with the free area of the map. At `dl: 40.0` and `da: 32`, a building with 1000 square metres of free space draws 1,280,000 candidates. Nobody has measured whether the threads of the sift still help at that size. Nothing in this documentation should be read as saying that it is.
