---
venue: IROS
year: 2024
repo: tu-darmstadt-ros-pkg__dynamic_direct_lidar_odometry
url: https://github.com/tu-darmstadt-ros-pkg/dynamic_direct_lidar_odometry
commit: 75b8632
paper: Efficient Dynamic LiDAR Odometry for Mobile Robots with Structured Point Clouds
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/ (fetch_data.sh, run_demo.sh, headless.launch, feed_scans.py, evaluate.py, summary.py)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "downloaded: DOALS small_town_simulation, complete (1.72 GB zip, 8.7 GB unpacked, no account); the authors' kantplatz sequence (public, 30.2 GB) not downloaded, over the 10 GB limit"
demo: "DDLO on all 1640 scans of small_town_simulation, one scan at a time, with clockwise and with recorded point order; IoU, precision and recall of the dynamic points within 25 m against the DOALS annotations, and trajectory error"
run_command: "docker build -t ddlo:demo . && bash docker/fetch_data.sh <data> && docker run --rm --user $(id -u):$(id -g) -v <data>:/data:ro -v <out>:/out ddlo:demo"
result: partial
result_detail: "small_town_simulation, no scan dropped, threshold 0.3: IoU/precision/recall 0.59-0.67/0.94-0.95/0.62-0.70 (6 runs, two computers) against 0.48/0.78/0.49 in the paper, so better than the paper but outside the +/-0.10 criterion set before the first run; with the azimuth order as recorded 0.46-0.52/0.94-0.95/0.46-0.52 (5 runs); the spread between runs comes from a data race in two OpenMP loops, without it two runs are identical; ATE 0.023 m over 269 m; kantplatz results not checked"
fixes: "message package built first (missing CMake dependency); headless launch without RViz and rosbag play; DOALS clouds made row-major and destaggered (the authors' row_major.bag is not published); scans fed one by one so that none is dropped; threshold 0.3 of the paper instead of 0.1 of DOALS.yaml"
image_size: 4.66 GB
build_minutes: 11
work_minutes: 115
date: "2026-12-24"
---

## Summary

DDLO builds in a ROS Noetic image and runs headless on the CPU. The paper gives one accuracy result on public data that fits the download limit: IoU, precision and recall of the dynamic points on the simulated `small_town_simulation` sequence of DOALS. The complete sequence was processed without dropping a scan.

With a correctly structured cloud and the paper's threshold (0.3), DDLO reaches **0.67 / 0.95 / 0.70** (repeat: 0.66 / 0.94 / 0.70), against **0.48 / 0.78 / 0.49** in the paper; repeated on a second computer, IoU 0.59 to 0.66, precision 0.94 to 0.95, recall 0.62 to 0.68 (three runs). That is better than the paper on all three, and outside the ±0.10 agreed for a pass, so the criterion failed. With the point order that the simulated sensor recorded, IoU and recall are close to the paper (IoU 0.46 to 0.52, recall 0.46 to 0.52) and precision stays higher (0.94 to 0.95). If a scan without any detection counts as precision 0, precision is 0.69 to 0.83, around the 0.78 of the paper.

The runs differ because two OpenMP loops of the detection share variables between threads. With these variables made private, two runs give identical files (see the reviewer note).

The first runs failed badly (IoU 0.11) because of our data conversion, not because of the method. The conversion and the threshold were changed after those runs; see Steps.

The result is **partial**: the input the authors used is not published and had to be rebuilt, the comparison was revised after failed runs, and the results on the authors' own `kantplatz` sequence (30.2 GB) were not checked.

## Repository

- Two ROS 1 packages in C++17: the messages and `dynamic_direct_lidar_odometry` (an extension of DLO). No Dockerfile, no tests, no evaluation script.
- Paper: DOI 10.1109/IROS58592.2024.10802045 (confirmed at Crossref, pp. 10137-10144), arXiv 2411.18443.
- `odomNode/evaluation/evaluate: true` makes the detection module write the indices of the dynamic points of every scan. This output of the authors' code is what we score.

| Data named in the README | Size | Access | What the paper reports on it |
| --- | --- | --- | --- |
| kantplatz (TUdatalib 4303, CC BY 4.0) | 30.17 GB in 10 bags | public, no account; the web page has a bot check, the repository's REST API lists the files | tracking of two persons, map quality (figures), Table I times. No ground truth for points or poses is listed |
| DOALS small_town_simulation (ETH, doi 10.3929/ethz-c-000788171, CC BY 4.0) | 1.72 GB zip | public, no account | IoU/precision/recall, Fig. 5, Table I times |
| DOALS, the four real places | 7.5 to 9.9 GB each | public | not used in the paper |

The kantplatz bags contain a LiDAR and an IMU topic according to their description. About 480 s of 128 x 1024 points account for the size, so fetching only the needed topics would not bring it under 10 GB.

## Steps

1. **Build.** `catkin_make` failed: `fatal error: dynamic_direct_lidar_odometry_msgs/save_pcd.h: No such file or directory`. Five libraries (`nanoflann`, `nano_gicp`, `detection`, `tracking`, `util`) include `odometry/ddlo.h` and do not declare that they need the generated messages. The documented `catkin build` finishes the message package first, so this concerns only `catkin_make`; the Dockerfile builds the messages first.
2. **No dropped scans.** `feed_scans.py` replaces `rosbag play`. It sends a scan only when the node has published the pose and the submap of the previous one. Every run gave 1638 poses for 1640 scans: by design the node uses the first scan to initialise and the second as first target. (Its status screen therefore always says "Dropped scans: 1".)
3. **Criterion, written before the first run:** all scans processed, and IoU, precision and recall each within 0.10 of 0.48 / 0.78 / 0.49. The metric is computed per scan on points within 25 m and averaged over the scans; a 0/0 is left out. Configuration: the published `DOALS.yaml` (threshold 0.1) and a plain column-major to row-major transposition, which is all the paper mentions.
4. **First runs: FAIL.** IoU 0.114, 0.113 and 0.120 (the last with one OpenMP thread). Reversing the columns (0.133), adding the vertical field of view of the OS1 (0.105) and threshold 0 (0.115) did not help. In the threshold 0 run, 50 % of the annotated points (mean per scan) had been taken for ground and 23 % were in rejected segments.
5. **Cause: our conversion.** DOALS imitates an Ouster OS1 Gen 1, whose rings look in different directions: in one measurement column neighbouring rings are up to 6.3 degrees apart. After a transposition, vertical neighbours in the image are not neighbours in space, so the ground filter and the segmentation cannot work. Each ring has to be shifted (offsets 0, -12, -24, -36 columns, measured from the first scan). The paper does not mention this step.
6. **Second finding: the threshold.** Fig. 5 of the paper shows that 0.48 / 0.78 / 0.49 belongs to a residuum threshold of 0.3, while `DOALS.yaml` has 0.1 (`ddlo.yaml` has 0.3). The text of the paper and the README do not name the value used for the 0.48 / 0.78 / 0.49.
7. **Criterion revised, after failed runs:** destaggered clouds and threshold 0.3; numbers, tolerance and averaging unchanged. The main run uses clockwise columns, because `projectResiduals` (`detection.cpp:226`) assumes the direction of a real Ouster. The simulated sensor turns the other way, so its recorded order (`LAYOUT=recorded`) was run as a variant.
8. **Main run: FAIL, because it is better than the paper** by 0.15 to 0.21. The rule was not changed.
9. **Checks afterwards.** In Fig. 5 precision falls at high thresholds while IoU and recall are equal, so there are no false points there. That fits an average in which scans without any detection count as precision 0. The recorded order was therefore run at four thresholds and compared under both ways of averaging.

## Result

Threshold 0.3 (the paper's numbers), IoU / precision / recall:

| Run | 0/0 left out (criterion) | 0/0 counted as 0 |
| --- | --- | --- |
| Paper, Sec. IV-C | 0.48 / 0.78 / 0.49 | |
| Clockwise (main), run 1 | 0.672 / 0.947 / 0.695 | 0.622 / 0.847 / 0.642 |
| Clockwise (main), run 2 | 0.661 / 0.937 / 0.695 | 0.612 / 0.829 / 0.643 |
| Clockwise (main), run 3, during review | 0.659 / 0.952 / 0.679 | 0.610 / 0.837 / 0.628 |
| Clockwise, second computer, run 1 | 0.621 / 0.937 / 0.644 | 0.575 / 0.821 / 0.596 |
| Clockwise, second computer, run 2 (demo of the branch) | 0.592 / 0.937 / 0.615 | 0.548 / 0.767 / 0.569 |
| As recorded, run 1 | 0.514 / 0.938 / 0.516 | 0.475 / 0.825 / 0.477 |
| As recorded, run 2 | 0.487 / 0.948 / 0.489 | 0.450 / 0.710 / 0.453 |
| As recorded, second computer, run 1 | 0.455 / 0.936 / 0.458 | 0.421 / 0.686 / 0.424 |
| As recorded, second computer, run 2 (demo of the branch) | 0.459 / 0.939 / 0.461 | 0.424 / 0.740 / 0.426 |

Other thresholds, against values read from Fig. 5 (about ±0.01). Our columns count 0/0 as 0:

| Threshold | Paper, Fig. 5 | As recorded | Clockwise |
| --- | --- | --- | --- |
| 0.0 | 0.45 / 0.58 / 0.68 | 0.476 / 0.629 / 0.685 | not run |
| 0.1 | 0.49 / 0.64 / 0.62 | 0.591 / 0.797 / 0.635 | 0.554 / 0.729 / 0.682 |
| 0.6 | 0.22 / 0.36 / 0.22 | 0.235 / 0.374 / 0.235 | not run |

With the recorded order and empty scans counted as 0, seven of the nine values in this table's "As recorded" column lie within 0.05 of the figure, and so does the first run at 0.3; IoU and precision at 0.1 are 0.10 and 0.16 higher. This suggests that the authors used the recorded order, but it was found after looking at the results and is not confirmed.

Without the destaggering (threshold 0.1, criterion averaging): 0.114 / 0.486 / 0.193 and 0.113 / 0.501 / 0.191.

**Trajectory** (our addition; the paper gives no number). RMSE after rigid alignment to the DOALS poses, 269 m path: 0.022 to 0.024 m in all DDLO runs, 0.023 m for plain DLO (`dynamicDetection: false`, run once on the transposed clouds). This agrees with the paper's remark that both localise equally well.

**Processing time**, information only: the machine was overloaded (load 8 to 30 on 8 threads) and the container had 2 CPUs. Mean total per scan 68 to 136 ms, against 40.0 ms in Table I. In the last run (load 8 to 10): total 80.0 ms, odometry 58.6 ms, dynamic part 20.9 ms.

Output of the default demo (second computer; processing times and other lines left out):

```
[demo] run clockwise_theta_0.3: dynamicDetection=true residuumHeightRatio=0.3 OMP_NUM_THREADS=2 ANG_BOTTOM=45 LAYOUT=clockwise
[demo] run recorded_theta_0.3: dynamicDetection=true residuumHeightRatio=0.3 OMP_NUM_THREADS=2 ANG_BOTTOM=45 LAYOUT=recorded
[demo] IoU / precision / recall of the dynamic points within 25 m, mean over the scans
[demo] order, threshold       empty scans left out    empty scans as 0        paper
[demo] clockwise, 0.3         0.592 / 0.937 / 0.615   0.548 / 0.767 / 0.569   0.48 / 0.78 / 0.49 (Sec. IV-C)
[demo]   1638 poses for 1640 scans (the node uses the first two to initialise), trajectory error 0.023 m over 269 m
[demo] recorded, 0.3          0.459 / 0.939 / 0.461   0.424 / 0.740 / 0.426   0.48 / 0.78 / 0.49 (Sec. IV-C)
[demo]   1638 poses for 1640 scans (the node uses the first two to initialise), trajectory error 0.024 m over 269 m
[demo] all scans processed: yes
```

## How to reproduce

```
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/tu-darmstadt-ros-pkg__dynamic_direct_lidar_odometry.git
cd tu-darmstadt-ros-pkg__dynamic_direct_lidar_odometry
docker build -t ddlo:demo .
bash docker/fetch_data.sh <data>          # 1.72 GB, 10.4 GB on disk with the unpacked bag
mkdir -p <out>                            # a new, empty folder for every run
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out ddlo:demo
```

Two runs of the complete sequence, about 6 minutes in total. The demo prints the values beside those of the paper and exits with 0 when all scans were processed; it gives no pass or fail. This default (both point orders, threshold 0.3) was chosen after the results were known. The first runs used an earlier version of the demo, with one point order and the verdict of step 3 (branch `osrr-replication`); the conversion, the feeding and the scoring are the same.

One order only: `-e LAYOUTS=clockwise`. Fig. 5: `-e LAYOUTS=recorded -e THRESHOLDS="0.3 0.0 0.1 0.6"`. Failed first attempt: `-e LAYOUTS=transposed -e THRESHOLDS=0.1`. Plain DLO in addition: `-e BASELINE=1`. No data race: `-e OMP_NUM_THREADS=1`.

## Limitations / notes

- **Not checked:** everything on kantplatz (tracking of the two persons with three ID changes, map quality, processing times on the OS-0 128) and the comparison with Dynablox. What could be scored there is the number of ID changes and the times.
- The authors' code runs unmodified. Ours are the conversion of the clouds, the feeding of scans and the scoring (the repository has no script for it). The metric details not given in the paper (averaging, empty scans) are our choice.
- Two runs with the same settings differ. The cause is a data race in the detection, see the reviewer note.
- Observations in the code, not changed:
  - `projectScan` and `groundRemoval` use variables declared outside their OpenMP loops (`detection.cpp:277`-`278` and `330`-`331`). Confirmed with a test. An earlier version of this log called it a race on paper, because the scores with one and two threads were similar (on the wrongly transposed clouds).
  - `DOALS.yaml` has `ang_bottom: 45`, the opening angle of the OS-0; the simulated OS1 covers ±16.6 degrees. The residuals are therefore projected to other rows than those of the range image. The correct angle does not improve the IoU, so this is a question and not an error with a known effect.
  - The code reads `odomNode/evaluation/cfgPath`, the YAML files have `pkgPath`. The effect is small: only the copy of the configuration file is missing in the evaluation folder (one error message); indices and poses are written.
  - `computeSpaciousness` reads one point past the end of the cloud (`odom.cc:898`, `<=` in the loop). The line comes from the original DLO, which still has it. One extra value cannot change the median visibly.
- `play_DOALS_data.launch` expects a file `row_major.bag` in the author's home folder; neither this file nor a converter is published.

## Reviewer note (2026-12-24)

Repeated on a second computer, with an image built there from the same files (8.5 min with 2 jobs) and a new download of the sequence. All runs: complete sequence, threshold 0.3, 2 CPUs, one run per line. The scores come from a separate script that works on the point order of the bag; it agrees with `evaluate.py` to the third decimal (the two runs of the branch demo were scored with `evaluate.py` only).

| Run | 0/0 left out | 0/0 counted as 0 | all points pooled |
| --- | --- | --- | --- |
| Clockwise | 0.621 / 0.937 / 0.644 | 0.575 / 0.821 / 0.596 | 0.494 / 0.873 / 0.533 |
| Clockwise, demo of the branch | 0.592 / 0.937 / 0.615 | 0.548 / 0.767 / 0.569 | 0.618 / 0.916 / 0.655 |
| Clockwise, 8 threads | 0.659 / 0.954 / 0.679 | 0.609 / 0.835 / 0.628 | 0.514 / 0.880 / 0.553 |
| Clockwise, private variables, 2 runs with identical files | 0.653 / 0.950 / 0.676 | 0.604 / 0.857 / 0.625 | 0.626 / 0.903 / 0.672 |
| As recorded | 0.455 / 0.936 / 0.458 | 0.421 / 0.686 / 0.424 | 0.548 / 0.943 / 0.566 |
| As recorded, demo of the branch | 0.459 / 0.939 / 0.461 | 0.424 / 0.740 / 0.426 | 0.266 / 0.962 / 0.269 |
| As recorded, 8 threads | 0.517 / 0.946 / 0.520 | 0.478 / 0.820 / 0.481 | 0.283 / 0.558 / 0.365 |
| As recorded, private variables | 0.540 / 0.969 / 0.541 | 0.500 / 0.834 / 0.501 | 0.494 / 0.985 / 0.498 |
| Clockwise, `ang_bottom` 17 | 0.584 / 0.820 / 0.711 | 0.541 / 0.738 / 0.657 | 0.307 / 0.369 / 0.644 |
| Clockwise, `ang_bottom` 17, private variables | 0.648 / 0.862 / 0.748 | 0.600 / 0.780 / 0.692 | 0.569 / 0.657 / 0.809 |

- **Data race.** One scan was given 300 times to `projectScan` and `groundRemoval`. With 1 thread all results are equal. With 2, 4 and 8 threads the range image differs from the 1-thread result in 299, 300 and 300 of the 300 runs, by 660 to 12000 of the 131072 pixels on average. With `private(range, row, col)` and `private(lower_ind, upper_ind, diffX, diffY, diffZ, angle) reduction(+ : count)` no pixel differs at any number of threads. Over the full sequence, two runs with these clauses write identical index files and poses. This explains the spread between our runs. It does not explain the difference from the paper with clockwise columns.
- **Precision 0.78.** Pooling all points, or counting empty scans as 1 (the convention of Dynablox), does not give the three values of the paper together. Counting empty scans as 0 with the recorded order does, within the spread of our runs: IoU 0.42 to 0.48, precision 0.69 to 0.83, recall 0.42 to 0.48. Measuring the 25 m horizontally changes nothing; without a range limit IoU falls to 0.2 to 0.3. With clockwise columns a limit of 20 m with empty scans as 0 lowers the values too (0.54 / 0.70 / 0.56). The convention of the authors remains unknown.
- **`ang_bottom`.** The elevations in the bag are +16.6 to -16.6 degrees in 64 rings (OS1; Table I of the paper says OS-1 64). Compared without the race, 17 instead of 45 gives the same IoU (0.648 and 0.653), more recall (0.748 and 0.676) and less precision (0.862 and 0.950).
- **Message dependency.** A plain `catkin_make -j2` fails in a new workspace. `add_dependencies(<library> ${catkin_EXPORTED_TARGETS})` for `util` alone is not enough; for all five libraries the build succeeds.
- **`computeSpaciousness`.** Cut out unchanged and compiled with the address sanitizer: heap-buffer-overflow, 0 bytes past the end; with `<` no error.
- **Paper.** Sec. IV-C, Fig. 5 and Table I were read from the page images. The repository has no issues, open or closed.
- **Failed first attempt and plain DLO.** Transposed clouds at threshold 0.1: 0.114 / 0.456 / 0.184, IoU as in the first runs. Trajectory error 0.022 to 0.024 m in all DDLO runs and 0.023 m with `dynamicDetection: false` (on the transposed clouds).
- **Branch.** The image was built from a fresh clone of the branch `osrr-docker` (7 min) and its default demo gave the output shown above, exit code 0.
- **Not repeated here:** the thresholds 0.0, 0.1 and 0.6 of the Fig. 5 comparison, and everything on kantplatz.
