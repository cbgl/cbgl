# Known gaps and deferred work

Recorded while this package was carried from ROS 1 Kinetic to ROS 2 Lyrical, and while its own copies of the scan matcher and the ray casting were replaced by `fsm_localisation` taken as a dependency. Nothing here stops the package answering. Every gap was left alone deliberately, and the reason is given so that the decision can be revisited rather than rediscovered. The last section is the exception. It records a comparison against the ROS 1 build, which has been run. That comparison settled two of the three questions it was meant to settle, and the third is still open.

Table of contents
=================

* [The algorithm](#the-algorithm)
* [What the sensor has to be](#what-the-sensor-has-to-be)
* [The node](#the-node)
* [What the tests do not cover](#what-the-tests-do-not-cover)
* [Build, packaging and linting](#build-packaging-and-linting)
* [What the comparison against the ROS 1 build settled, and the one thing it did not](#what-the-comparison-against-the-ros-1-build-settled-and-the-one-thing-it-did-not)

## The algorithm

### The sift sees holes in a scan that the refinement does not

A scan is reduced once, up front, and the same reduced scan feeds the sift, the refinement and the selection. But the gap filling happens inside the matcher, not before it. So a scan with a run of unmeasured rays is sifted with those rays skipped, while the matcher matches a version of it where they were filled by interpolation across the gap. Measured on a fixture with a forty ray hole, the filled ranges differ from the truth by up to 1.11 m across the chord.

This holds for a scan already `size_scan` rays long, which every scan is where `size_scan` is zero. One whose rays lie on the angles they are compared at reaches the sift as the sensor gave it. One whose rays lie off them is read at those angles with its gaps left missing. A gap grows by two rays at most. Away from the seam of a whole turn, a gap of m rays between two measured rays leaves at most (m + 1) r compared rays missing, rounded up, where r is the sensor's spacing over the compared spacing, so one ray more where the two spacings agree. A scan reduced to fewer rays is filled before the sift, so the sift and the matcher see the same filled ranges.

This is the division of labour the design asks for: reduction and gap filling belong to the matcher, and the metric counts only rays that are valid on both sides. It is recorded because the sentence "the same reduced scan feeds all three stages" is true of the vector handed over and not of what the matcher then does with it, and somebody will eventually read the first and assume the second.

### A measurement entirely at maximum range is refused coherently but not informatively

Where the measured scan itself reports nothing but its maximum range, every candidate scores infinity, so the survivors of the sift are arbitrary and the matcher then refuses each of them on its own first cast. The run is refused, correctly, but under the least specific reason available rather than under one saying that the measurement carried no information. A test pins the current behaviour, so making it more informative would be a deliberate change rather than an accidental one.

### One refusal has two sources, and one of them is not reachable through an occupancy grid

`no_scorable_pose` is raised where the winning pose scores infinity, which means its cast met nothing anywhere.

On the refined paths that cannot happen through an occupancy grid. The matcher tests every step against the grid's own free space, so a corrected pose is always on free space of the same map, and a cast in a bounded room always meets a wall. The guard is kept because `Localiser` is built around `FSM::GridReference` rather than an occupancy grid by name, so a caller may hand in something else.

On the `none` path it is raised from the sift's own best score instead, with no refinement between the cast and the refusal. That source is reachable: a hypothesis whose cast met nothing scores infinity and, where every hypothesis does, the best of them still does.

### Hypotheses are drawn at cell centres

A drawn position is the centre of a free cell. On a map of twenty centimetre cells that is up to fourteen centimetres of error in the pose the refinement starts from, which the refinement has to absorb. Drawing uniformly within the chosen cell instead is a three line change that does not touch the interface. It has now been measured and it is not needed: holding the build and the maps fixed and changing only the draw, the cell centre set was equal or slightly better in all seven pairs measured, and jittering each hypothesis inside its own cell moves the distance to the nearest hypothesis by a few millimetres either way. That measurement was taken at a density of 15, which was then the shipped value. At that density the spacing between hypotheses is about 0.26 m, which dwarfs a quantisation of at most 0.141 m. At the shipped density of 40 the spacing is about 0.16 m, and the draw has not been measured at that density.

## What the sensor has to be

### A sensor that does not see all the way round is supported, with one caveat

This was a gap and is no longer one. The map is read all the way round at the angular resolution of the scan the sift works from, the sensor's own where `size_scan` is 0, which is more readings than that scan carries, and only the middle window of that is compared: the part of the turn the sensor could have seen. The rotation that yields a candidate is still over the whole turn, so what a candidate is labelled with does not depend on the aperture.

There used to be a caveat here saying the refinement did not follow, so a narrower sensor wanted `refinement_method: "icp"`, and that nothing measured the other combination. Nothing did, and when it finally was measured the caveat turned out to be describing a defect rather than a property. The scan matcher refinement was never told what the sensor covered, so it read the map over a whole turn and matched it against a fraction of one. That is repaired in `fsm_localisation`, whose corrector now takes the aperture as a required argument. The `icp` value was removed later, and the scan matcher, now the only refinement, follows the sensor at any aperture it can cover.

A scan whose first ray does not sit half its own span behind the sensor's heading, or which claims to span more than a turn, is still refused at the point of use rather than answered wrongly. Refusing is the honest form of the limitation: such a scan is perfectly legal, and reading it as though it agreed with this convention would return a confident answer rotated by whatever the two differ by.

## The node

### The map's own frame is warned about rather than checked

The answer's coordinates are in whatever frame the grid's origin is expressed in, and its label is `fixed_frame_id`. Nothing ties the two together, so publishing a map in one frame and configuring another gives an answer that is numerically right and labelled wrong. The node logs a warning naming both frames and does not refuse, because a mismatch is a configuration smell rather than an impossibility, and because refusing would break a working setup that happens to name its frames differently. `fsm_localisation` ignores the map's frame too.

### The fixed covariance is a seed and not an estimate

With `covariance_source` at `fixed`, `initial_cov_xx`, `initial_cov_yy` and `initial_cov_aa` are written onto the answer exactly as they were configured. Nothing measures them and nothing about a run changes them, so a run that recovered the pose to a millimetre and a run that scraped in at half a metre are published with the same three numbers. They are there because a consumer such as amcl wants a covariance to be seeded with, and the shipped values are the ones the ROS 1 package shipped.

`covariance_source` at `estimate`, the default, publishes an estimate made from the match and from the survivors. On the recording of one robot, an rb1, the answers within 0.5 m of the logged pose had a median error of 3.1 cm and stated a median standard deviation of 9.8 cm. The likely reason why the estimate is wider than the error is that `map_covariance_scale` also sets how much a survivor with a poor fit counts, and a scale of its own for the survivors is not built. [Covariance](doc/covariance.md) gives the measured figures.

### No setting can be changed while the node runs

Every parameter is read once, at construction, and carries a read-only descriptor. A runtime set is therefore refused rather than accepted and silently ignored, which is the honest of the two behaviours, but it does mean there is no dynamic reconfiguration at all. Relaunching is the way to change a setting.

No setting carries a descriptor **range**, deliberately. A range makes the middleware reject an out-of-range override with its own message, which names the setting but not the value it was given, where every refusal in this package names both. The wording belongs to the two validators.

### Four refusals go beyond what the interface documentation lists

Each is worded like the rest and each follows `fsm_localisation`. A negative value for any whole-number setting, since a negative integer read as unsigned becomes an enormous positive one that no validator can tell from a deliberate setting. A non-finite or negative `tf_lookup_timeout`, which would otherwise reach a duration constructor undefined. An empty `map_topic`, `output_pose_topic` or `scan_topic`. And a frame id that is empty or begins with a slash, which closes the ROS 1 version's hardcoded slashed frame at the door rather than downstream.

### The caster method name and the scan reliability name are the node's alone to refuse

Neither the algorithm's validator nor the matcher's has a rule for either. The node refuses an unknown name when it parses it, in the same words the other refusals use. This is a seam rather than a hole, and it is recorded so that nobody moves the check into a validator that has no business owning it.

## What the tests do not cover

### Three of the ROS 1 defects have no counterpart to test

The version this port replaces carried at least fifteen defects. Thirteen were found by reading it against its own documentation, of which ten are guarded by a named test that would catch a regression. Two more were found later, while its hypothesis dispersal was being measured: a dropped map origin orientation, and a grid cast that never subtracts the map origin at all. Both are demonstrated in the sibling repository and neither has a counterpart here, the arithmetic they live in having gone with the code. The other three were removed by deleting the code that held them, so there is nothing left to test: a variable length array on the stack in the PNG conversion, a read before the start of an empty region list in the scan interpolation, and two allocations that were never freed. All three went with the PNG round trip, the interpolation routine and the vendored particle filter respectively.

### The linter pass is thinner than its count suggests

Six linters run and all six pass, but of them only five examine anything of this package and one skips itself. `cppcheck` skips itself entirely on the current image for upstream performance reasons, all fifteen of its cases, and skips `fsm_localisation` identically. `uncrustify` and `cpplint` are not among the six at all: they are switched off exactly as `fsm_localisation` switches them off, which is a gap rather than a decision: the house style is enforced at review rather than by a tool.

### Concurrency was established rather than assumed, and the arrangement rests on a compile-time guarantee

The sift is split by hypothesis index, one thread per contiguous chunk, each writing only into its own slice, with the ranking computed afterwards from the whole vector, so the answer does not depend on the thread count. One map serves every thread rather than one caster being built per thread. That is safe because all three casters in `fsm_localisation` are read only with their caches compiled out, held that way by a static assertion in that package. If that assertion is ever relaxed, this arrangement stops being safe and one caster per thread becomes necessary.

## Build, packaging and linting

### The arithmetic options were this package's to set and no longer are. Closed

This entry described a hazard and it is now repaired rather than documented. What it said: the two options were read by a header-only file that `fsm_localisation` had already compiled with its own settings, so which definition survived linking was the linker's choice, and setting them on this package alone was not enough.

That was a live hazard while both packages were only ever built from source together. It becomes a worse one the moment `fsm_localisation` arrives already built, from a package manager, because then its arithmetic is settled and nothing here can revisit it, while an option here would still appear to offer the choice.

So this package has no such option any more. `fsm_localisation` records what it was built with, and this package reads that record and follows it, refusing at configure time a `fsm_localisation` too old to carry it. The two options keep their `fsm_localisation` names and now govern both packages from one place.

### The exported CMake extras file earns nothing today

`cmake/cbgl-extras.cmake` guards the creation of an imported FFTW target, and that target already exists by the time the file runs, because `fsm_localisation`'s own extras file runs first through the exported dependency. The file is kept because the layout names it and because it makes the requirement a stated one rather than an accident of include order, and it costs a consumer nothing.

**It stopped earning nothing and then went back to earning nothing.** While the point to line refinement was carried, this file was the only thing that created the imported target for the matcher that refinement needed, and it carried the refusal that stopped a static link to an LGPL library. That refinement is gone, so both of those went with it, and the paragraph above is true of the file again. It is still kept, for the reasons that paragraph gives.

### A configuration notice from CGAL cannot be removed

CGAL's own configuration hook emits a notice about the build type being empty. Removing it would take either setting a build type, which would fight the explicit optimisation flags this package sets, or setting CGAL's own opt-out variable, which `fsm_localisation` does not do. Left alone, and identical to what that package emits.

### Neither this repository nor its proof tree carries a pre-commit configuration

Neither does the rest of this family. There is therefore nothing for a pre-commit pass to run, and the absence is recorded here rather than being skipped silently at every commit. Adding one would be a change to how the family works rather than to this package.

## What the comparison against the ROS 1 build settled, and the one thing it did not

That comparison lives in a sibling repository, `cbgl-tests`, laid out beside this one so that recordings, containers and build outputs never weigh down a clone of the package. **It has now been run.** Both halves of it, as each build ships and with both handed one hypothesis set, over seven scenario and resolution pairs, 5600 trials, against the ROS 1 build at `fb9dab1` of 15 May 2024, which was then the last state whose caster ran. The tip has since been repaired and runs too, so that phrasing no longer identifies a state on its own; the commit does. Its figures are in that repository's own results document. Two of the three questions below are answered by it, and so is the cell centre question higher up this file.

### The wider translation bound is right and stays at 1.2 m

`xy_bound` is shipped at 1.2 m against the matcher's own default of 0.2 m, because a survivor of the sift stands at a cell centre and can be a cell or more from the truth. Measured over the 1005 trials that met the bar: the answer sits a median of 0.124 m from the nearest hypothesis it was handed, ninetieth percentile 0.224 m, worst 0.370 m, and 165 of the 1005 are beyond 0.2 m. So a 0.2 m bound would clip about one trial in six. The ROS 1 build needs the same reach, 0.132 m median and 0.364 m worst, so the requirement comes from the density of 15 that both builds shipped when this was measured, and not from anything this port chose. The refinement is not wandering: all 1005 landed inside the bar.

### Refining against the map costs less per run, by three to five times

The ROS 1 refinement casts once per survivor and this one casts at every pose it tries, so a refinement is not obviously cheaper per survivor. The whole run is nonetheless faster. Measured on the real map at two hundred trials a side, with both builds carrying every repair made to date: 5.1 times against the ROS 1 scan matcher path, 4.5 times against its point to line path at three quarters of a turn, and 4.0 times against that path at a full turn.

An earlier reading of this gap put the point to line ratio at 6.09 to 10.35 times. That was measured before the ROS 1 line was repaired, and its point to line path was then carrying a defect in how it sized a cast, which cost it both accuracy and time. The figure above replaces it. An earlier version of this entry also said that `top_k_caers` governs execution time far more than the map's size does. That holds in a small room only. In the room of [doc/performance.md](doc/performance.md), which has about five and a half square metres of free space, ten times as many candidates cost a fifth of a second and fifty times as many survivors cost three seconds. In a large hall, on one scan and one thread, the sift took 5.03 s and the refinement 0.17 s at a density of 15, and 13.47 s and 0.16 s at 40. There the size of the map and `dl` govern the time.

### Whether the concurrency holds up on a real building is still open

The hypothesis count is proportional to the map's free area, so a building with 1000 square metres of free space draws 1,280,000 candidates at the shipped density of 40 and 32 headings. The largest map the comparison ran on is a rebuilt real environment of about 202 square metres of free space, and it ran there at a density of 15, which draws about 3,000 positions or 97,000 candidates. At 40 that map draws about 8,100 positions or 258,000 candidates. The comparison therefore reached about a thirteenth of the case this entry is about, so nothing here answers it and nothing in [doc/performance.md](doc/performance.md) should be read as claiming otherwise. The sift is the part that grows with the map. It is the cheap half in the small room of the performance page only. In a trial on one scan in a large hall, with one thread at a density of 40, the sift took 13.47 s and the refinement 0.16 s, so a lower `dl` shortens a run there.
