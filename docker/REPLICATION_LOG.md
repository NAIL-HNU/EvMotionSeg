---
venue: ICRA
year: 2026
repo: NAIL-HNU__EvMotionSeg
url: https://github.com/NAIL-HNU/EvMotionSeg
commit: e9ebc86
paper: Real-time Motion Segmentation with Event-based Normal Flow
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/deps.repos, docker/entrypoint.sh, docker/run_demo.sh, docker/fetch_data.sh, docker/eval_eed.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded authors' EED normal-flow files (Google Drive, 190 MB) + EED ground-truth boxes (IROS_Dataset-2018-independent-motion.zip, 62 MB)
demo: runs motion_segmentation headless on the four EED sequences of Table II with the per-sequence parameters from cfg/EED.yaml and scores the detection rate against the EED GT boxes
run_command: docker build --progress=plain -t osrr/nail-hnu__evmotionseg:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -u $(id -u):$(id -g) -v <data>:/data -v <out>:/out -e OUT_DIR=/out osrr/nail-hnu__evmotionseg:demo
result: partial
result_detail: "Method builds and segments all 4 EED sequences (61/200/56/84 windows, 3-28 ms per window); output images match the authors' released result PNGs (drawn-pixel Jaccard 0.83, same scores under our evaluator), but our automatic Table II detection rate is 18.5-22.2/28.6-32.5/0/0 % (mean 11.8-13.0 % over 3 runs) vs paper 96.3/98.7/100/100 % (mean 98.75): pre-set criterion (mean >= 88.75 %) FAIL; no evaluation code released, metric reading ambiguous"
fixes: apt snapshots.ros.org 403 -> packages.ros.org with current ros.key; EMSGC catkin deps (catkin_simple, dvs_msgs only, glog/gflags_catkin, eigen_catkin, eigen_checks, minkindr, minkindr_conversions) pinned to commits; hard-coded /home/bell data_file_path overridden by private params; results/ and results_next/ created before the run (node does not create them); node never exits (ros::spin) -> demo stops it once every queued window has its PNG; own detection-rate evaluator (none released) and fetch script for the Drive files and EED GT zip
image_size: 4.16 GB
build_minutes: 4
work_minutes: 55
date: "2026-12-20"
---

## Summary

EvMotionSeg (ICRA 2026) segments independently moving objects from event-camera **normal flow** (precomputed
with VecKM): one normal flow per downsampling cell, Delaunay neighbours, affine motion models initialised from
the normal flow and from box prediction, then alternating GCO graph cuts and Ceres model fitting (EMSGC-style).
The catkin package builds in a Noetic container and runs headless on the authors' EED normal-flow files.
Its output images are essentially the same as the result PNGs the authors put on Google Drive. The paper's
headline quantitative result (Table II, EED detection rate, mean 98.75 %) could **not** be reproduced: no
evaluation code is released, and with our pre-set reading of the metric the detection rate is about 12 % on
our outputs. The authors' own released PNGs get the same scores, so the gap is in the metric or the label
selection, not in the run. Result: **partial**.

## Repository

- `src/MotionSeg.cpp` (1116 lines), `include/motionseg/MotionSeg.h`, `src/MotionSeg_node.cpp`. Third-party
  libraries: `thirdparty/gco`, `thirdparty/delaunator`.
- The input is three text files per sequence: `events.txt`, `flow_xy.txt` and `undistorted_normalized_xy.txt`. The
  node reads them from `data_file_path`, which is joined to the file names without a separator, so the
  trailing `/` matters. It writes `results/<i>.png`, `results_next/<i>_next.png` and `timestamp.csv`
  (`MotionSeg.cpp:23-34, 965-981`).
- `GenerationLoop` (`MotionSeg.cpp:60-94`) splits time into windows of length `interval`, at most 300 windows,
  paced in real time by `ros::Rate`. Windows with fewer than 5 nodes are skipped.
- `ProcessingLoop` (`:96-149`) prints `total time: <ms>` for each window. The node then calls `ros::spin()`
  and never exits.
- `downsamplingBG` seeds its RANSAC with `std::random_device` (`:186-188`), so runs are not bit-identical.
- `cfg/EED.yaml` sets the active parameters for what_is_background. The values for the other three EED
  sequences are only in comments: fast drone 0.015/6000/60000, light 0.02/1300/12000, occlusions
  0.01/6500/60000, background 0.01/22000/400000 (interval/smooth_term/label_term). Every `data_file_path` is
  under `/home/bell/...`.
- There is no evaluation code, no ground truth, no Dockerfile and no tests.
- The Drive folder linked in the README holds events, normal flow, flow visualisations (`frames/`) and the
  authors' result PNGs (`results/`) for EED (4 sequences), EVIMO1 box/table and EMS corridor/cast.

## Steps

1. **Paper and target.** I downloaded arXiv 2602.20790 and extracted its text. Target: **Table II**, EED
   detection rate in %, our method: fast drone 96.30, lighting variation 98.70, occlusions 100.00, what is
   background 100.00, average 98.75. These values equal 26/27, 76/77, 13/13 and 14/14 of the GT boxes in the
   EED zip, so the denominators match the public GT files. Table IV (runtime, EVIMO, i7-14700K: subtotal
   21.98 ms) is informational only.
2. **Pass criterion, fixed in the Dockerfile header and `run_demo.sh` before the first run:** mean detection
   rate over the 4 sequences ≥ 88.75 % (paper − 10 points). Primary reading, in `docker/eval_eed.py`:
   - For each GT box, take the result image whose window centre is nearest in time.
   - A detection succeeds if some non-background label's convex hull BD satisfies |BD∩BG| > 0.5·|BG| and
     |BD∩BG| > |BD∖BG|. This is our reading of Eq. 12 and of EMSGC/Mitrokhin 2018 ("at least 50 % overlap";
     the paper's notation does not say what the 0.5 is relative to).
   - Grey, the colour of the largest label, is background.
   I did not change the criterion after the runs.
3. **Data.** I listed the Drive folder with `gdown --json` (1859 files). I downloaded the 12 EED text files
   (190 MB) and, for validation, the authors' EED result PNGs. EED GT came from the link on prg.cs.umd.edu/BetterFlow
   (`https://obj.umiacs.umd.edu/dvs-independent/IROS_Dataset-2018-independent-motion.zip`, 62 MB). The old
   `prg.cs.umd.edu/EED` page returns 404. Its `events.txt` timestamps match the authors' files, so GT and
   events share one clock.
4. **Build.** `ros:noetic-ros-base-focal`: switched apt from snapshots.ros.org (403) to packages.ros.org.
   `catkin_simple(ALL_DEPS_REQUIRED)` needs every package.xml dependency, so `docker/deps.repos` imports the
   EMSGC dependency set pinned to commits. From rpg_dvs_ros only `dvs_msgs` is built; the other packages get
   CATKIN_IGNORE because they need libcaer. `catkin build -j3 -p 3`, `MAKEFLAGS=-j3`. Everything built on the
   first try (all 9 packages, 23 s). Warnings: `register` in gco; gflags_catkin's ExternalProject forces
   `make -j8` in its own sub-make ("-j8 forced in submake" in the build log). That is upstream behaviour of that
   dependency and builds a tiny library.
5. **Demo script.** `run_demo.sh` does the following:
   - starts roscore;
   - runs `rosrun motion_segmentation motion_segmentation` with private parameters for each sequence, writing
     to `$OUT_DIR/<seq>` with symlinked inputs and pre-created `results*` dirs;
   - waits for `finish` and for every queued window to have its PNG, then stops the node with SIGINT;
   - runs the evaluator.
6. **Run 1** (bugs in my script, not in the method):
   - fetch failed twice: gdown 5.2.0 has no `--retries` (I replaced it with a retry loop), and an unzip pattern
     did not match (`*/boundingbox.txt` now).
   - Then `grep '^finish'` also matched the node's `finished clear labels`, which stopped light_variations
     after 97 of 200 windows. I changed it to an exact match.
   - A second race: the two node threads share stdout, so `nodes size:` lines can be interleaved and the
     queued count was one short in run 2 occlusions (55 vs 56 PNGs). Counting now matches anywhere in the
     line and also waits until no new PNG has appeared for 3 s. Run 4 has all windows (occlusions 56).
7. **Runs 2, 3, 4.** Results are in the table below. Run 3 used the default non-root `USER evms` with a
   read-only data mount; runs 2 and 4 used `-u $(id -u):$(id -g)`.
8. **Visual check.** I overlaid GT boxes on the result images (overlays not included):
   - what_is_background: the object is segmented as the red (second-largest) label, inside the GT box, but
     its sparse points cover less than half of the box.
   - occlusions: the object is segmented in the first frames. Later frames have no non-background label at
     all (object behind the occluder), or the label sits next to the GT box (GT time offset, as the paper's
     Fig. 4 caption says).
9. **Evaluator validated on the authors' outputs.** The authors' released `results/*.png` for occlusions (56)
   and what_is_background (84) have the same frame counts as our runs:
   - Mean Jaccard of drawn pixels, authors vs ours: 0.825 (occlusions) and 0.831 (background). Coloured
     (non-background) pixels: 5344 vs 4947 and 9695 vs 9425. The remaining differences come from the RANSAC
     random seed.
   - Scored with our timestamps, the authors' PNGs give the same detection rates as ours: occlusions 0/13
     (inside 2/13), background 0/14 (inside 11/14).
   - Their released `timestamp.csv` has 25 lines at about 33 ms spacing and does not belong to these 84
     images.
   - The authors' fast_drone (91 images) and light_variations (300 images) folders come from different
     intervals than the cfg comments: 61 and 200 windows here, so they cannot be compared frame by frame.
     On fast_drone, scored with our 0.015 s timestamps anyway, their images give 7/27.
10. **Timing (informational).** EVIMO1 box (authors' Drive files, `cfg/evimo_table.yaml` parameters,
    `undistorted_xy.txt` used as the position file): 66 windows (the sequence is 2 s long), mean 47.57 ms,
    median 39.14 ms per window with `--cpus=3`. Paper Table IV: 21.98 ms subtotal on an i7-14700K. On EED the
    per-window mean is 3.0-28.0 ms.

## Result

Detection rate, % of GT boxes (`best` = primary, any single non-background label; `union` = one hull over
all non-background labels; `inside` = looser reading |BD∩BG| > 0.5·|BD|, added after run 1 and for
information only):

| Sequence (GT boxes) | Paper Table II | Run 2 best | Run 3 best | Run 4 best | Run 4 union | Run 4 inside | Authors' PNGs best / inside |
| --- | --- | --- | --- | --- | --- | --- | --- |
| fast drone (27) | 96.30 | 18.52 | 18.52 | 22.22 | 22.22 | 55.56 | (7/27 = 25.9, other interval) |
| lighting variation (77) | 98.70 | 28.57 | 32.47 | 29.87 | 25.97 | 42.86 | n/a (other interval) |
| occlusions (13) | 100.00 | 0.00 | 0.00 | 0.00 | 0.00 | 7.69 | 0.00 / 15.38 |
| what is background (14) | 100.00 | 0.00 | 0.00 | 0.00 | 0.00 | 78.57 | 0.00 / 78.57 |
| mean | 98.75 | 11.77 | 12.75 | 13.02 | | 46.17 | |

Run 1, with the early-stop bug (light_variations truncated at 97 windows), gave 22.22 / 16.88 / 0 / 0, mean 9.78.

Run 4 output (end of the run log):

```
[demo] fast_drone: 61 windows segmented, mean segmentation time 6.17 ms (paper Table IV, EVIMO: 21.98 ms)
[eval] fast_drone: frames=61 gt_boxes=27 best=6/27 (22.22 %) union=6/27 (22.22 %) inside=15/27 (55.56 %) max|dt|=7.6 ms
[demo] light_variations: 200 windows segmented, mean segmentation time 5.50 ms (paper Table IV, EVIMO: 21.98 ms)
[eval] light_variations: frames=200 gt_boxes=77 best=23/77 (29.87 %) union=20/77 (25.97 %) inside=33/77 (42.86 %) max|dt|=10.0 ms
[demo] occlusions: 56 windows segmented, mean segmentation time 2.97 ms (paper Table IV, EVIMO: 21.98 ms)
[eval] occlusions: frames=56 gt_boxes=13 best=0/13 (0.00 %) union=0/13 (0.00 %) inside=1/13 (7.69 %) max|dt|=5.2 ms
[demo] what_is_background: 84 windows segmented, mean segmentation time 23.52 ms (paper Table IV, EVIMO: 21.98 ms)
[eval] what_is_background: frames=84 gt_boxes=14 best=0/14 (0.00 %) union=0/14 (0.00 %) inside=11/14 (78.57 %) max|dt|=4.9 ms
[demo] detection rate per sequence [%]: 22.22 29.87 0.00 0.00 (paper Table II: 96.30 98.70 100.00 100.00)
[demo] (info only) looser 'inside' reading per sequence [%]: 55.56 42.86 7.69 78.57
[demo] RESULT: FAIL (mean detection rate 13.02 %, threshold 88.75 %; paper 98.75 %)
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/NAIL-HNU__EvMotionSeg.git
cd NAIL-HNU__EvMotionSeg
docker build --progress=plain -t osrr/nail-hnu__evmotionseg:demo .
mkdir -p <data> <out>
# downloads ~250 MB into <data> on first run (docker/fetch_data.sh), then runs and scores the 4 EED sequences
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -u $(id -u):$(id -g) \
    -v <data>:/data -v <out>:/out -e OUT_DIR=/out osrr/nail-hnu__evmotionseg:demo
# outputs: <out>/<seq>/results/*.png, <out>/<seq>/timestamp.csv, <out>/<seq>.log, <out>/<seq>.json
```

To score other result images: `python3 docker/eval_eed.py --results <dir> --timestamps <timestamp.csv>
--gt <data>/IROS_Dataset/<seq>/boundingbox.txt --interval <s>`. Note that the light-variation GT is in
`light_variations/strobe/`.

## Limitations / notes

- **Why partial, not failed:**
  - The method builds, runs on the paper's own released inputs, and reproduces the authors' released output
    images.
  - What could not be reproduced is the Table II number, and the authors' evaluation procedure is not public.
  - Under our pre-set reading of the metric the authors' own PNGs also score about 0 % on occlusions and
    background, so Table II must rest on a different protocol: a different overlap definition, manual or
    selected labels (`cfg/EED.yaml` has a comment `selected_labels: 12,8` for fast drone), different frame
    matching, or dense masks.
  - Not confirmed: which of these it is. The paper itself calls the metric coarse and notes time offsets
    between the GT boxes and the events.
- **Remaining gap even under the looser reading.** In some occlusion frames there is no non-background label
  at all, so no hull-based overlap test can give 13/13 from these images.
- **Parameters.** The per-sequence values come from the comments in `cfg/EED.yaml`, as the only source. The
  authors' stored fast_drone and light_variations results were made with other intervals (91 and 300
  images, against 61 and 200 here).
- **Timing.** Not comparable to Table IV: we used 3 CPU cores in Docker, not an i7-14700K, and the node's
  `total time` covers the per-window segmentation, not pre-processing. EVIMO box was 47.6 ms mean, against
  the paper's 21.98 ms.
- **Not run:** EVIMO IoU (Table III), because the GT masks are not in the Drive folder; EMS qualitative
  sequences; computing normal flow with VecKM (precomputed flow used, as the README instructs).
- **Determinism.** RANSAC uses `std::random_device`, so results vary slightly between runs (fast drone 5-6
  boxes, light variation 22-25 boxes).
- **Real-time pacing.** `ros::Rate` paces the windows in wall-clock time, while processing runs on its own
  thread with an unbounded queue. No window is dropped, even when processing is slower than real time.
- **Build parallelism.** gflags_catkin's ExternalProject ignores `-j3` and uses `make -j8` for its own small
  build.
- **Working files** (kept locally, not in this repository): build and run logs, the outputs of runs 1, 2
  and 4, the GT overlays, the data used by the demo (190 MB + GT), and the Drive copies including the
  authors' EED result PNGs and EVIMO1 box (430 MB).
- **Resources.** CPU only, `--cpus=3`.

## Reviewer note (2026-12-20)

Checked: runs 2, 3 and 4 print `[demo] RESULT: FAIL` with mean detection rates 11.77 / 12.75 / 13.02 % against the 88.75 % threshold; the run-4 evaluator lines give occlusions best 0/13 and what_is_background best 0/14, as reported. An overlay of the occlusions frames (authors' result PNGs above, ours below) shows practically identical segmentations; in several frames the red object cluster lies inside the GT box but is much smaller than it, so it fails the "hull covers more than half of the box" reading. The low rate therefore mostly reflects the metric reading, not the run, but without the authors' evaluation code that cannot be settled. The Jaccard values were recomputed afterwards with a small script (mean per-frame Jaccard of the non-white pixels): 0.825 / 0.831 against runs 1 and 2, and 0.823 / 0.830 against run 4 (the coloured-pixel counts in step 9 come from different runs: 4947 from run 1, 9425 from run 2). The authors' PNGs were also re-scored with `docker/eval_eed.py` and our timestamps: occlusions 0/13 (inside 2/13), what_is_background 0/14 (inside 11/14), as stated above.

The result stays `partial`: the method builds and reproduces the authors' released outputs on their inputs, but the paper's Table II numbers were not reproduced, and Table III (EVIMO IoU) was not run.
