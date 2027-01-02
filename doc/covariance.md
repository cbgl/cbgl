# Covariance

The node publishes its answer with a covariance, which says how uncertain the answer is. This page explains the two places it can come from, how the estimate compares with the errors of a real robot, and what the estimate does not see. [Covariance, for maintainers](covariance_maintenance.md) holds the formulas and the details of the measurements.

## Fixed or estimated

With `covariance_source` at `fixed`, the node publishes `initial_cov_xx`, `initial_cov_yy` and `initial_cov_aa` as they are set. They say nothing about the answer.

With `estimate`, the default, the node publishes a covariance over x, y and heading. It is the sum of two parts.

* **How firmly the scan holds the answer.** `fsm_localisation` moves the refined answer a small step each way and measures how much worse the scan fits there. If the fit hardly changes in some direction, the variance in that direction is large. [Its own page on covariance](https://github.com/fourier-scan-matcher/fsm-localisation/blob/lyrical-devel/doc/covariance.md) gives the method.
* **How far the other survivors stand.** A survivor that stands far from the answer is a second possible answer. Each refined survivor adds its squared distance from the answer, weighed by how well it fits. A larger scale lets survivors that fit worse count for more. In a symmetric room with two equally good answers half a turn apart, the heading variance grows by half of pi squared, which is a standard deviation of 127 degrees.

The node works out the covariance for the pose of the sensor and then carries it to the pose of the robot, with the same step that carries the pose.

With `refinement_method` at `none`, the node estimates the first part at the best candidate of the sift. There is no second part, because no survivor is refined. Use `fixed` there. That candidate may stand well away from the right pose, the estimate leaves this out, and the scale was not fitted for it.

## The settings

`map_covariance_scale` multiplies the first part. It also decides how quickly a survivor that fits worse loses its weight, so a larger scale lets more survivors count. `max_uncertainty_xy` and `max_uncertainty_t` are the most that the first part can state in a direction that the map does not constrain. Neither limits the second part.

## What a real robot showed

The estimate was checked on a recording of one real robot, an rb1. It is 564 s long, with a 268 degree scanner of 1073 rays and a map of 1 cm cells. The node's method localised every 10th logged pose from nothing, 667 times. It did so once at the shipped density, `dl: 40.0`, and once at `dl: 15.0`, which was the default before. The reference was the pose that AMCL logged on the robot.

If a covariance is right, 95 per cent of the answers lie inside the 95 per cent ellipse of their own covariance, jointly in position and heading. In the table, "inside" means inside that ellipse, and every figure is measured.

| | `dl: 40.0`, the default | `dl: 15.0` |
| --- | --- | --- |
| Answers within 0.5 m of the logged pose | 94.5 per cent | 92.5 per cent |
| Median error of those answers | 3.1 cm and 0.6 degrees | 3.1 cm and 0.6 degrees |
| Median standard deviation of those answers, the larger of x and y, and the heading | 9.8 cm and 1.9 degrees | 50 cm and 7.7 degrees |
| All answers, inside | 96.6 per cent | 97.2 per cent |
| All answers in the second half of the recording, inside | 97.7 per cent | 96.8 per cent |
| Answers more than 0.5 m off, inside | 84 per cent of 37 | 74 per cent of 50 |

The table above was measured with `metric: caer`, the default. The same 667 scans ran once more at `dl: 40.0` with `metric: truncated_squares`. The covariance weighs the survivors by `caer` under both metrics, so this run checks whether the estimate still covers the errors when the other metric chooses the answer. It does.

| At `dl: 40.0` | `caer` | `truncated_squares` |
| --- | --- | --- |
| Answers within 0.5 m of the logged pose | 94.5 per cent | 94.3 per cent |
| Median error of those answers | 3.1 cm and 0.6 degrees | 3.1 cm and 0.5 degrees |
| Median standard deviation of those answers, the larger of x and y, and the heading | 9.8 cm and 1.9 degrees | 9.8 cm and 1.9 degrees |
| All answers, inside | 96.6 per cent | 97.2 per cent |
| All answers in the second half of the recording, inside | 97.7 per cent | 98.3 per cent |
| Answers more than 0.5 m off, inside | 84 per cent of 37 | 84 per cent of 38 |

On this recording `truncated_squares` shows no gain. It found 629 of the 667 poses within 0.5 m, and `caer` found 630. Both found 627 of them.

The scale was fitted with the corrections of `fsm_localisation` on the first half of the same recording, so the second half is the check. These runs used 3467, which is the fitted value before it was rounded to 3500. With the scale at 1, almost no answer lies inside. [Covariance, for maintainers](covariance_maintenance.md#measurements-on-a-real-robot) gives those figures.

**The estimate covers the errors at both densities, and it is much narrower at the default one.** At `dl: 40.0`, the median standard deviation of an answer within 0.5 m is about three times its median error. At `dl: 15.0` it is about sixteen times. The same scale also lets survivors with a poor fit count nearly in full, and that is the likely reason why the estimate is still wider than the error (inferred). A run with a separate scale for the survivors would show whether that is so.

So `estimate` suits a consumer that must not trust a wrong answer. Set `fixed` when the consumer only needs a seed.

## What it does not see

* **A wrong answer that no other survivor contradicts.** If every survivor settles on one wrong place, the covariance describes that place and can be small.
* **An answer that no survivor came near.** If the right place is not among the survivors, nothing in the run points to it.
