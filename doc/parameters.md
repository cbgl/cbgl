# Parameters in detail

This page gives the reasons behind several settings and their history. The tables of every setting, with its meaning and its default, are in [Parameters](../README.md#parameters) in the README.

## Frames

### The sensor's frame

The sensor's own frame is not a parameter. The node reads it from the scan message, and it finds where the sensor sits on the robot by looking `base_frame_id` up against it. The same transform also says whether the sensor is mounted upside down, with its z axis pointing down, so no setting is needed for that.

### `tf_broadcast`

`tf_broadcast` defaults to `false`, because it writes into a transform tree that belongs to someone else. The shipped file turns it on, which is what the ROS 1 package shipped.

## Dispersal and sift

### `metric`

The metric says how well the scan fits the map at a pose. It does two jobs. In the sift it scores every candidate, and the best few survive. After the refinement it scores the refined survivors, and the best one is the answer. One setting covers both jobs.

`caer` is the sum, over the rays, of the absolute difference between the measured range and the range that the map gives. A ray that ends 5 m short, on a pallet that the map lacks, counts as much as 100 rays that are 5 cm off. So a few such rays can make a wrong pose look better than the right one.

`truncated_squares` is the mean of the squared differences, and no difference counts for more than a limit. The limit is about six times the median absolute difference of a pose (4 times 1.4826). A ray that ends on a pallet counts as the limit, whether it ends 1 m or 5 m short. In the sift every candidate has the limit that its own median gives. In the choice all refined survivors share one limit, that of the survivor with the smallest median.

Use `caer` where the place looks like the map. Use `truncated_squares` where the scan sees things that the map lacks. What counts is that the map lacks them, and not that they move. A walking person and a parked pallet do the same harm.

Use `caer` with a sensor that reports its maximum range where it sees nothing. When more than half of the rays read the maximum range in both the scan and the map, the median difference is 0. The limit is then 0 too, and `truncated_squares` can no longer tell such poses apart.

The table below was measured in simulation at `dl: 40.0`, on 24000 scans over five maps, from small rooms to large halls. Half of the scans saw boxes that the map does not show, on at least 15 per cent of the rays of a whole turn. The boxes stood still. A scan counts as localised when its answer lies within 0.5 m and 5 degrees of the truth. The interval is the 95 per cent interval of the gain, in percentage points. Each figure is rounded on its own.

| Scans | Number | `caer` | `truncated_squares` | Gain | Interval |
| --- | --- | --- | --- | --- | --- |
| all | 24000 | 81.0 % | 87.5 % | 6.5 | 5.8 to 7.1 |
| with boxes | 12000 | 63.6 % | 77.8 % | 14.1 | 13.0 to 15.3 |
| without boxes | 12000 | 98.4 % | 97.2 % | -1.2 | -1.5 to -0.9 |
| without boxes, 360 degree sensor | 4000 | 99.8 % | 99.8 % | -0.1 | -0.2 to 0.1 |
| without boxes, 270 degree sensor | 4000 | 99.4 % | 99.0 % | -0.4 | -0.8 to 0.0 |
| without boxes, 180 degree sensor | 4000 | 96.1 % | 93.0 % | -3.1 | -3.9 to -2.3 |

So `truncated_squares` loses a little in a place that looks like the map, and a sensor with a narrow view loses most. It also takes more time. On one thread it took 1.07 times as long as `caer` on simulated scans of 360 rays in a turn, and 1.30 times as long on 8 rb1 scans of 1073 rays. [Performance](performance.md#what-the-metric-costs) gives the details. On the recording of one real robot, an rb1, it shows no gain. Of 667 scans, 94.3 % were localised within 0.5 m of the logged pose with `truncated_squares`, and 94.5 % with `caer`. Nobody has measured either metric on a real robot among things that are known to be missing from the map.

`top_k_caers` keeps its name under both metrics. It counts the survivors, whichever metric chose them. [The metric, for maintainers](metric_maintenance.md) explains how the sift saves time with `truncated_squares`, and how the tests hold both metrics.

## Refinement

### The canonical scan matcher was removed

The ROS 1 package offered a second refinement, Andrea Censi's canonical scan matcher, and shipped with it selected. This version does not have it. It was ported, and then removed after the scan matcher was measured against it.

The measurement used three quarters of a turn and a thousand trials. The scan matcher answers 99.6 per cent of trials inside half a metre and five degrees, with a median error of 0.8 mm. The canonical scan matcher answers 99.8 per cent, with a median error of 4.3 mm. The scan matcher is also the quicker of the two. At a full turn, the scan matcher was ahead on every measure.

The canonical scan matcher cost an LGPL v3 dependency with no ROS 2 release. It also cost three patches against a commit that upstream has not moved since 2022. One of those patches corrected a write past the end of a buffer. Nothing that the canonical scan matcher did was worth that cost.

### Sensors that do not see all the way round

A sensor that cannot see all the way round is supported with either value of `refinement_method`. The sift is what supports such a sensor. The sift reads the map all the way round, at the angular resolution of the scan it works from. That resolution is rounded to the nearest spacing that divides a turn evenly. That gives more readings than the scan has. The sift then compares only the middle window of those readings, as long as the scan. That window is the part of the map that the sensor could have seen.

With `size_scan` at `0`, as shipped, the sift works from the sensor's own scan. So the map is read at the sensor's own angular resolution. With any other value, the scan is first reduced to `size_scan` rays. The map is then read at that coarser spacing, which is the aperture of the scan divided by `size_scan`.

With `fsm`, the refinement and the final selection also cast a whole turn and compare only that middle window. With `none`, nothing is refined, and the best candidate of the sift is the answer.

The scan must state what it covers through `angle_min` and `angle_increment`, and it must be centred on the sensor's heading. A scan that is not centred is refused at the point of use. [The scan is not centred](troubleshooting.md#the-scan-is-not-centred) explains why.

### What this documentation used to say

This documentation used to say that a narrower sensor needed the other refinement, because the scan matcher matched a full turn against a full turn. That was a defect in the scan matcher path, not a property of it. Nothing told that refinement what the sensor covered. So it read the map over a whole turn and matched it against three quarters of one. Such a match settles on a wrong answer and does not fail. The defect is repaired, and after the repair the second refinement had no use left.

## Matcher

### `size_scan`

`size_scan` is how many rays a scan is reduced to, once, before the sift. The sift, the refinement and the selection all work from that same reduced scan. Each of them casts a whole turn from the map, at the angular spacing of the reduced scan. It then compares only the middle of that cast, as wide as the reduced scan. `0` uses every ray the scan carries. Any other value refuses a scan that carries fewer rays than that value.

The shipped `0` refuses no scan for its ray count. It takes every ray the scan carries, whatever the aperture of the sensor. The shipped value used to be `360`, a full turn of rays. So a sensor that covered three quarters of a turn at the same spacing carried 270 rays, and it was refused as too short. Nothing derives the value from the aperture, and the refusal names `size_scan`, not the aperture.

### Why some shipped values differ from the defaults

`xy_bound` is shipped at 1.2 m, against the matcher's own default of 0.2 m. A survivor of the sift stands at the centre of a cell, and it can be a cell or more from the truth. In the matcher, `xy_bound` says how far from its first start a match may start again after it went wrong. In the shipped file it also limits how far a refinement moves the position, because `enforce_translation_bound` is on.

`enforce_early_gearup`, `enforce_translation_bound` and `recover_on_failed_sift` are behaviours that are always on in the matcher that this algorithm originally shipped with. They are optional in the matcher that it now borrows. The shipped file turns all three on. With them off, the node would refine with a different matcher under the same name.

### `ray_search`

`ray_search` defaults to `angular`, which did not exist when the ROS 1 package was written. `windowed` is what that package used. It is kept so that a run can be compared against results published before `angular` existed.
