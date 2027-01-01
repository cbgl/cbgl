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

The estimate was checked on a recording of one real robot, an rb1. It is 564 s long, with a 268 degree scanner of 1073 rays and a map of 1 cm cells. The node's method localised every 5th logged pose from nothing, 1334 times, at the shipped settings. The reference was the pose that AMCL logged on the robot. Half of the answers lie within 3.4 cm of the logged pose, and 106 of the 1334 lie more than 0.5 m from it.

If a covariance is right, 95 per cent of the answers lie inside the 95 per cent ellipse of their own covariance, jointly in position and heading. The figures below cover all answers (measured).

| `map_covariance_scale` | Inside | Median standard deviation, the larger of x and y |
| --- | --- | --- |
| 1 | 0.1 per cent | 0.1 cm |
| 3500, the default | 97.2 per cent | 61 cm |

The scale was fitted with the corrections of `fsm_localisation` on the same recording. These runs used 3467, which is the fitted value before it was rounded.

**The estimate covers the errors, but it is far too wide for most answers.** The answers within 0.5 m of the logged pose have a median error of 3.2 cm and 0.6 degrees. They state a median standard deviation of 50 cm and 8 degrees. The likely reason is that the same scale also lets survivors with a poor fit count nearly in full (inferred). A run with a separate scale for the survivors would show whether that is so.

So `estimate` suits a consumer that must not trust a wrong answer. Of the 106 answers more than 0.5 m off, 78 per cent lie inside their ellipse. A consumer that reads the estimate trusts a right answer less than it could, because of the 3.2 cm against 50 cm above. Set `fixed` when the consumer only needs a seed.

## What it does not see

* **A wrong answer that no other survivor contradicts.** If every survivor settles on one wrong place, the covariance describes that place and can be small.
* **An answer that no survivor came near.** If the right place is not among the survivors, nothing in the run points to it.
