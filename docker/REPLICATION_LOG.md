---
venue: ICRA
year: 2025
repo: TAU-CGL__uav-fdml-public
url: https://github.com/TAU-CGL/uav-fdml-public
commit: 1aa2582
paper: Indoor Localization of UAVs Using Only Few Measurements by Output-Sensitive Preimage Intersection
languages: C++, Python, Lua
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/demo/{run_demo.py,reference.tsv,suggested_fixes.patch}
base_image: ubuntu:24.04
gpu_required: "no"
data: "bundled (10 scenes); reference results from the authors' development repository (TAU-CGL/uav-fdml, commit ceb170a, results_v3.csv, MIT)"
demo: "184 of the 640 settings of the authors' simulation sweep, 10 localizations each, compared with their stored results"
run_command: "docker build -t uav-fdml . && docker run --rm uav-fdml"
result: partial
result_detail: "Released code: true pose contained in 1000 of 1000 checked localizations, none empty, but the demo prints FAIL: 152/184 settings comparable (need 166) and ISPRS volume 1.32 times the authors' stored value (limit 1.25). With a filter that the release has commented out, 177 of 178 comparable settings match the stored voxel counts exactly, but this filter loses the true pose in 101 of 1000 localizations. The paper's text is closed access, so its printed numbers were not compared; the real flights were not repeated"
fixes: "SKIP_PKG_RESOURCES=false so that the scenes are packed; Release build; .dat files made writable for the non-root user; second program with the commented-out filter active; no upstream file edited"
image_size: 1.59 GB
build_minutes: 5
work_minutes: 110
date: "2026-12-24"
---

## Summary

Partial. The released method works: on the authors' own scenes, the set of poses it returns contained the true pose in all 1000 localizations
where we measured this properly. But the released code does not repeat the authors' stored results, and our criterion, fixed before the first run, fails.

The cause is known. The stored results were made with a filter at the end of `localize()` that drops voxels touching the map.
The release has these five lines commented out. With them active, the voxel counts match the stored ones exactly in 177 of 178 comparable settings.
The filter also loses the true pose in about 10 % of the simulated localizations, so the released version is the better one for the paper's guarantee.
The authors moved the filter to the viewer (button "Filter Voxels"), with the comment that a UAV keeps a reasonable clearance from the map
(`apps/demo/include/demo.h:48`). With such a clearance the filter is reasonable; the simulated poses do not always have it.

Only simulation was covered. We could not read the paper itself (IEEE, no open copy found), so nothing here is compared with its printed numbers.

## Repository

- `include/fdml/fdml.h`: the method. It divides the space (x, y, z, heading) into voxels and keeps those that agree with every distance measurement.
- `apps/experiments`: the simulation experiment. It runs headless. `apps/demo`: OpenGL viewer, built but not run.
- `third-party/LightEngine3`: the graphics engine. `.gitmodules` lists it as a submodule, but all its files are in this repository, so
  `git submodule update --remote` has nothing to fetch. Commit 1aa2582 fixes its version.
- `resources/fdml/scans`: two labs, three Perlin-noise terrains, five ISPRS indoor scans.
- `docs/SupplementaryMaterials.pdf`: proofs only, no result tables.
- Four commits, one branch, no issues or pull requests (24 December 2026).
- The development repository `TAU-CGL/uav-fdml` is public. Its commit ceb170a (15 September 2024, "Upload final results in simulation") holds
  `results/results_v3.csv`, the file name that the released `python/figures/sim_figures.py` reads. `fdml.h`, `fdml_utils.h`,
  `experiment_accuracy.cpp` and all ten scenes are byte-identical between that commit and the release. So is the engine library `le3`
  (LightEngine3 commit 608778f, the submodule version of that time).

## Steps

1. Looked for the paper: arXiv, the lab's page, Unpaywall, Semantic Scholar and Crossref have no open copy. Read the abstract and the supplement.
2. Wrote the pass criterion before the first run. Subset, 184 of 640 settings with 10 localizations each, k = 4, 6, 8, 10, 20, 30, 40, 50:
   - A: all 10 scenes, delta 0.1, epsilon 0;
   - B: both labs, delta 0.1, epsilon 0.01, 0.025, 0.05;
   - C: both labs, delta 0.05, epsilon 0 and 0.01;
   - D: the Perlin scenes, delta 0.1, epsilon 0.01.

   PASS needs all of:
   - the true pose is contained in 100 % of the localizations that did not reach the 30 s limit;
   - at least 90 % of the settings have the same number of "timeouts" as the reference;
   - for each scene group, over those settings, the geometric mean ratio of the localization volume (XYT) lies in 0.8-1.25 and the mean position error is within 20 %.
3. Amended the first point during the image build, still before any run, after reading the reference rows. The code counts every empty result as a timeout, so
   this point uses non-empty results and empty ones are reported separately. Two settings without reference values count as not comparable.
   The thresholds did not change.
4. Built the image. This worked the first time.
5. The first start failed in all settings: `Could not open *.dat file 'engine.dat'`. The engine opens its archives for writing and our non-root user did not own them. Fixed in the Dockerfile.
6. Ran the subset with the released code: FAIL (below). Our counts were nearly always a little higher than the reference.
7. Looked for the cause. CGAL's box-triangle test is the same in versions 5.4 to 6.0 apart from names and types. The history of `fdml.h` showed the filter, commented out on
   14 September 2024 (c8ec4c3), the day the first part of these results was stored.
8. Built a second program with only those five lines active and ran the same subset with the same evaluator.
9. This run showed that the success flag is not reliable (below), so we measured containment again with the flag reset for each localization.

## Result

| | Authors (`results_v3.csv`) | Released code | Filter active |
| --- | --- | --- | --- |
| Settings with the same number of empty results | - | 152 of 184 | 178 of 184 |
| Settings with identical mean voxel count | - | 6 | 177 |
| Empty results | 35 | 0 | 35 |
| Volume XYT, ratio to the authors: lab363 | 1 | 1.073 | 1.000 |
| lab446 | 1 | 1.149 | 0.995 |
| Perlin | 1 | 1.064 | 1.000 |
| ISPRS | 1 | **1.321** | 1.000 |
| Mean position error, ISPRS (own comparable settings) | 4.170 / 2.858 m | 4.209 m | 2.858 m |
| Crash (segmentation fault) at k = 4, epsilon 0 and 0.01 | perlin1 rows are empty | perlin1, perlin2, perlin3 | perlin1, perlin2, perlin3 |
| Demo verdict | - | FAIL (points 2 and 3) | FAIL (point 1) |

Containment measured with the flag reset (100 settings with delta 0.1 and k of at least 6, 10 localizations each):

| | Released code | Filter active |
| --- | --- | --- |
| True pose contained, epsilon 0 | 650 of 650 | 575 of 650 (29 empty) |
| True pose contained, epsilon 0.01 | 350 of 350 | 324 of 350 |

Released code:

```
[demo] ground truth inside the result in all non-empty results: True
[demo] empty results, counted as timeouts by the code: 0 (authors 35) of 1780; 0 of them well before the time limit
[demo] comparable settings: 152/184; identical voxel count: 6
[demo] lab363  n= 45  volume XYT 2.8690 % (authors 2.6671 %), mean ratio 1.0727  error XYZ 1.2723 m (authors 1.1903 m)
[demo] lab446  n= 40  volume XYT 0.3694 % (authors 0.3264 %), mean ratio 1.1493  error XYZ 1.0118 m (authors 0.9821 m)
[demo] perlin  n= 41  volume XYT 2.3428 % (authors 2.2181 %), mean ratio 1.0642  error XYZ 1.2619 m (authors 1.2572 m)
[demo] isprs   n= 26  volume XYT 0.0469 % (authors 0.0313 %), mean ratio 1.3213  error XYZ 4.2094 m (authors 4.1700 m)
[demo] checks: {'ground_truth_contained': True, 'comparable': False, 'close_to_authors': False}
[demo] RESULT: FAIL
```

Filter active:

```
[demo] ground truth inside the result in all non-empty results: False
[demo] empty results, counted as timeouts by the code: 35 (authors 35) of 1780; 35 of them well before the time limit
[demo] comparable settings: 178/184; identical voxel count: 177
[demo] lab363  n= 48  volume XYT 2.5070 % (authors 2.5070 %), mean ratio 1.0000  error XYZ 1.1298 m (authors 1.1298 m)
[demo] lab446  n= 48  volume XYT 0.2682 % (authors 0.2723 %), mean ratio 0.9951  error XYZ 0.8322 m (authors 0.8320 m)
[demo] perlin  n= 42  volume XYT 2.1654 % (authors 2.1654 %), mean ratio 1.0000  error XYZ 1.2285 m (authors 1.2285 m)
[demo] isprs   n= 40  volume XYT 0.0204 % (authors 0.0204 %), mean ratio 1.0000  error XYZ 2.8575 m (authors 2.8575 m)
[demo] checks: {'ground_truth_contained': False, 'comparable': True, 'close_to_authors': True}
[demo] RESULT: FAIL
```

The runs repeat: the 100 settings run again with the released method gave the same position errors as the first run.
A repeat with the filter active and the final image, on the two labs only, matched the authors' voxel counts in 96 of 96 settings. That includes the one that
differed before (lab446, k 4, epsilon 0.025), whose result depends on memory past the end of a vector.
The two programs together show that the difference from the stored results comes from the filter and not from the machine or the library versions.

### Faults found in the code

- **Success flag not reset** (`fdml_utils.h:311`). `metrics.conservativeSuccess` is set to true and never cleared between iterations. After one success, all
  later localizations of that setting count as successes. For the released method the true rate is 100 % anyway; with the filter it is 90 %.
- **Empty results counted as timeouts** (`fdml_utils.h:152`). All 35 in our filtered run came from settings that ended in less than 30 s, so none was a timeout. They are left out of the averages. The released method gave no empty results.
- **Read past the end at k = 4** (`fdml_utils.h:295`). `isGoodTrajectory()` reads `groundTruths[4]`, which does not exist when k = 4. Confirmed with
  `-D_GLIBCXX_ASSERTIONS`. It explains the crashes, and probably the empty perlin1 rows in the authors' file and the one setting that differs (lab446, k 4, epsilon 0.025).
- **No noise when epsilon > 0** (`fdml_utils.h:247`). The noise switch is `params.epsilon < 1e-6`, so noise is added only when it is zero. With epsilon > 0 the
  measurements are exact and only the error bounds grow. Is this intended? Not confirmed. With the switch reversed (Gaussian noise with sigma epsilon on the odometry), the two labs gave
  152 of 160 (epsilon 0.01), 142 of 160 (epsilon 0.025), 121 of 160 (epsilon 0.05) true poses contained.
  A Gaussian often exceeds a bound of one sigma, and the heading bound `errorOdometryR` is set but not used, so a rate below 100 % is expected there.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TAU-CGL__uav-fdml-public.git
cd TAU-CGL__uav-fdml-public
docker build -t uav-fdml .
docker run --rm -e OMP_NUM_THREADS=3 uav-fdml                       # released code, about 20 minutes
docker run --rm -e OMP_NUM_THREADS=3 -e FDML_PROGRAM=experiment_accuracy_cleaning uav-fdml   # filter active, about 16 minutes
```

That branch has the first version of the demo, which prints FAIL for both programs, for the reasons above.
The files next to this log are a later version, described in the last section.

## Limitations / notes

- Not covered: 456 of the 640 settings (fine delta or large epsilon on the big scenes), the viewer, and the flights with the Tello drone. The development
  repository has two short flight files, but without a true start pose, so they were not used.
- The authors' file says success 1.0 in every setting. Our filtered program reports less in 13 settings, although the voxel counts are the same. Why? Not explained; their
  program may have differed in how it recorded success.
- The position error is the distance to the mean of all returned voxels. When several places fit the measurements, this mean lies between them, so errors of
  metres are normal here and match the authors' file. The heading error is near pi because the true heading is always 0 and voxels lie on both sides of 0 = 2 pi.
- Times are only indicative (3 CPUs, other work on the computer): median 2.5 times the authors' stored times in the released run. The README command builds without optimization; one
  setting then took 1600 ms instead of 115 ms per localization.
- README: the package list contains a typing error (`py0ppipthon3`), and with its build command `fdml.dat` is not made, because `SKIP_PKG_RESOURCES` is true by default.
  See the last section for the tested commands.
- The build used 2 jobs and all containers 3 CPUs, without GPU.

## Reviewer note (2026-12-24)

- The equal voxel counts were counted again from the two run logs with a separate script. `fdml_utils.h` was read: `conservativeSuccess` is only ever set to
  true inside the loop, every empty result is counted as a timeout, and `isGoodTrajectory()` reads five poses whatever k is.
- The one change of the criterion (17:25, before the first run at 17:27) concerns how empty results are named. Both programs fail it, on different points, and this stays.
- `partial`: the released code runs and keeps the true pose in all checked cases, and the stored results of the authors come out of it with five commented lines
  active. The printed numbers of the paper (closed access) and the flights were not checked.

## Later checks (2026-12-24)

**Where the filter went.** Commit c8ec4c3 of the development repository ("Comment out the cleaning code", 14 September 2024) commented out the five lines
(`fdml.h:306-310`). Commit ceb170a (15 September, "Upload final results in simulation + cleaning voxels in viz") added the same step to the viewer, as the button
"Filter Voxels". The neighbouring comment explains it: "We can assume that the UAV has a reasonable clearance from boundary of the environment".
The filter removes the true pose only if its voxel touches the map, so the lost poses are simulated start poses very close to the map.
The README and the supplement do not say which version made the figures.

**Two small fixes**, `docker/demo/suggested_fixes.patch`:
- the success flag is reset for each localization;
- `isGoodTrajectory()` compares the first five poses, or all of them if there are fewer.

| Check | Result |
| --- | --- |
| AddressSanitizer, k = 4, released code (lab446, perlin1, perlin2) | heap-buffer-overflow, read at `fdml_utils.h:295` |
| AddressSanitizer, k = 4, with the patch (lab446, perlin1) | no error |
| 184 settings with the patch | all run to the end, exit code 0; true pose contained in 1840 of 1840, none empty |
| Mean voxel counts, with and without the patch, k of 6 or more | identical in all 161 settings |
| The same, k = 4 | 15 of the 17 settings that the released code finishes differ, because the trajectories change |

With the patch, criterion 2 has 156 of 184 comparable settings and the ISPRS volume ratio is 1.37, so criteria 2 and 3 still fail, as for the released code.

**README commands**, in a clean `ubuntu:24.04` container:
- the package list stops with "Unable to locate package py0ppipthon3"; with `python3` in its place it is complete and the project builds;
- after `cmake -B build && make -C build` the experiment stops with "File '/fdml/scans/labs/lab363.obj' does not exist in any archive";
- after `cmake -B build -DCMAKE_BUILD_TYPE=Release -DSKIP_PKG_RESOURCES=false && make -C build` it runs.
  The wiki of the development repository already asks for a Release build and a separate packing step.

**The demo now** runs three programs (released code; with the patch; with the filter) and prints each criterion with the limits of step 2.
Its exit code covers the working parts: the released program runs for k above 4, the patched one runs in all settings and always contains the true pose,
and the one with the filter meets criteria 2 and 3. `STRICT=1` asks for everything. The default run takes 30 settings (all scenes, delta 0.1, epsilon 0, k = 10, 20, 30):

```
[demo] criteria, with the limits fixed before the first run:
[demo]   1. true pose in 100 % of the non-empty results: released PASS, fixed PASS, filter FAIL
[demo]   2. same number of empty results in at least 90 % of the settings: released FAIL, fixed FAIL, filter PASS
[demo]   3. volume ratio 0.8-1.25 and position error within 20 %, each group: released FAIL, fixed FAIL, filter PASS
[demo] working parts: OK
```

In this run the filter gave the stored mean voxel count in 30 of 30 settings.

```bash
docker build -t uav-fdml .
docker run --rm uav-fdml                    # 30 settings, about 5 minutes with 2 CPU cores
docker run --rm -e SUBSET=full uav-fdml     # 184 settings, about one hour
```
