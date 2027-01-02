# Covariance, for maintainers

This page holds what the [Covariance](covariance.md) page leaves out. The code is in `cbgl.cpp`, and the part that estimates one match is in `match_covariance.hpp` of `fsm_localisation`.

## The curvature of the answer

The refinement gives every survivor a covariance `C`, a scale `s` and the steps that it was measured with. The scale `s` is the position step over the number of rays whose range difference lies within that step. Only the `C` of the winner goes into the answer.

Without refinement, `siftedCovarianceOf` makes the same estimate at the best candidate of the sift. It fills the missing readings of the reduced scan first, as the matcher does.

## The spread of the survivors

Each refined survivor has a `caer`, the summed absolute range difference between the scan and the map at its pose. A survivor `j` weighs `exp(-(caer_j - caer_lowest) / (a * s * N))`, where `caer_lowest` is the lowest `caer` of the survivors, `a` is `map_covariance_scale`, `s` is the scale of the winner and `N` is the number of rays. The survivor with the lowest `caer` weighs 1. With `metric: caer` that survivor is the winner.

The weights come from `caer` under both values of `metric`. The factor `a` was fitted on sums of absolute range differences in metres, and the score of `truncated_squares` is a mean of squares, so it cannot go into that formula without a new fit. Where the two metrics disagree, the survivor that `caer` prefers keeps a large weight, and the covariance about the published pose grows.

Survivors are taken from the lowest `caer` to the highest. A survivor within one step of a pose already counted, along x, along y and in heading, is left out, because ten survivors that settled on one place are one answer and not ten.

The spread is the weighted mean of each counted survivor's offset from the winner, multiplied by itself as an outer product, with the heading difference wrapped. It is taken about the winner and not about the mean, because the winner is the pose that is published. The published covariance is `C` plus the spread. In a symmetric room with two equally good answers half a turn apart, each weighs a half, and the heading variance grows by half of pi squared.

## From the sensor to the robot

The covariance `C` belongs to the pose of the sensor. The node publishes the pose of the robot, so it applies `J C J'`, where `J` is the Jacobian of the composition with respect to the sensor's pose. `composedCovariance` of `fsm_localisation` does this. An uncertain heading of a sensor that sits ahead of the robot's origin also moves the robot sideways.

## Measurements on a real robot

The recording is the one of the [Covariance](covariance.md#what-a-real-robot-showed) page, and every figure is measured. An answer is inside when its squared distance from the reference, weighed by its covariance, is at most 7.815 for x, y and heading together, 5.991 for the position and 3.841 for the heading. The halves are cut by time. The scale was fitted on the first half of the recording with the corrections of `fsm_localisation` and not with the answers of this package. `rng_seed` was the number of the frame plus one, so no two answers share their hypotheses.

| Scale | Half | Answers | Joint | Position | Heading |
| --- | --- | --- | --- | --- | --- |
| 1 | first | 638 | 0.0 | 0.0 | 4.7 |
| 1 | second | 696 | 0.1 | 0.6 | 10.9 |
| 3467 | first | 638 | 97.2 | 97.2 | 98.6 |
| 3467 | second | 696 | 97.3 | 98.1 | 98.9 |

The table above was measured on every 5th logged pose, 1334 in all, at `dl: 15.0`, which was the default then. The table below was measured on every 10th logged pose, 667 in all, at the scale 3467 and on one thread. It compares the two densities with `metric: caer`, and the two metrics at `dl: 40.0`.

| `metric` | `dl` | Answers | Number | Joint | Position | Heading |
| --- | --- | --- | --- | --- | --- | --- |
| `caer` | 40 | first half | 319 | 95.3 | 96.9 | 97.2 |
| `caer` | 40 | second half | 348 | 97.7 | 99.1 | 97.7 |
| `caer` | 40 | within 0.5 m | 630 | 97.3 | 98.4 | 98.1 |
| `caer` | 40 | more than 0.5 m off | 37 | 83.8 | 91.9 | 86.5 |
| `caer` | 15 | first half | 319 | 97.5 | 97.2 | 98.4 |
| `caer` | 15 | second half | 348 | 96.8 | 98.3 | 98.9 |
| `caer` | 15 | within 0.5 m | 617 | 99.0 | 98.9 | 99.2 |
| `caer` | 15 | more than 0.5 m off | 50 | 74.0 | 84.0 | 92.0 |
| `truncated_squares` | 40 | first half | 319 | 95.9 | 97.2 | 97.5 |
| `truncated_squares` | 40 | second half | 348 | 98.3 | 100.0 | 98.6 |
| `truncated_squares` | 40 | within 0.5 m | 629 | 97.9 | 98.7 | 98.4 |
| `truncated_squares` | 40 | more than 0.5 m off | 38 | 84.2 | 97.4 | 92.1 |

The weight of a survivor divides by `a * s * N`. On this recording `s * N` is at least the smallest position step, 2 cm, so at a scale of 3500 the divisor is at least 70 m. A survivor that fits 5 cm worse on each of the 1073 rays then still weighs at least 0.46 (derived).
