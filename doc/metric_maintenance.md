# The metric, for maintainers

This page holds what [The metric](parameters.md#metric) leaves out. The score of `truncated_squares`, its limit and its shortcut are in `truncated_squares.cpp`. The sift and the choice that use them are in `cbgl.cpp`.

## The shortcut in the sift

The median takes most of the time of a score of `truncated_squares`. The sift only needs the best `top_k_caers` candidates, so it skips the median of a candidate that is proven not to be one of them. The threads share a list of the lowest scores so far. When more than half of the rays of a candidate differ by so much that half of them already reach the highest score in that list, the candidate gets infinity in place of its score.

Which candidates are skipped depends on how the threads ran. The survivors and their scores do not. When two of the lowest scores are equal, which of the two the ranking keeps depends on all scores. The sift then scores every candidate again, in full.

## The choice

The choice has one limit for all refined survivors, that of the survivor with the smallest median difference. With a limit of its own, a survivor that fits badly would also cut its differences later. The covariance does not use this score. [Covariance, for maintainers](covariance_maintenance.md#the-spread-of-the-survivors) says why.

## The recorded survivors in the tests

`LocaliserUnderEveryMetric` sifts the first scan of the fixture on the coarse grid, at `dl: 40.0` and seed 3, and compares the ten survivors and their scores with recorded ones. Those of `caer` come from version 1.1.0. Those of `truncated_squares` come from the program that the metric was first measured with.

A score may differ from the recorded one by 1e-5 of its value. This tolerance lies between two measured differences.

* **Between two builds.** The same code ran 40 times with each metric, half of the runs built with the flags of the node and half with exact arithmetic. No score differed from the recorded one by more than 1.9e-7 of its value.
* **Between two survivors.** The two closest scores of the recorded rankings lie 7.4e-4 of their value apart. The two metrics rank the survivors differently from the third on.

A survivor may lie 1e-6 m or 1e-6 rad from the recorded one. The recorded positions are rounded, by at most 4e-8 m.

The test does not compare refined answers, because in a normal build they do not repeat to the last digit. The likely cause is that `fsm_localisation` picks the plan of its Fourier transform by timing, unless it is built with `FSM_LOCALISATION_DETERMINISTIC_FFT` (inferred). Ten runs of a normal build over 90 refined localisations with a fixed seed gave more than one answer in 10 of the 90 with `caer` and in 8 with `truncated_squares`. All but one of them differed by less than 1e-15 m. The one differed by up to 6 mm and 0.6 degrees, with `truncated_squares`. The number of threads made no difference. Ten runs of a build with that option and with exact arithmetic gave one answer each time. The survivors were the same in every run of either build.
