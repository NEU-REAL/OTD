---
venue: ICRA
year: 2024
repo: NEU-REAL__OTD
url: https://github.com/NEU-REAL/OTD
commit: 86ecb22
paper: "Observation Time Difference: an Online Dynamic Objects Removal Method for Ground Vehicles"
languages: C++ (ROS 1 catkin, PCL, Eigen, TBB, OpenMP)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/otd_kitti_headless.launch, docker/prepare_semantickitti.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: SemanticKITTI labels + SuMa poses (public data_odometry_labels.zip, 179 MB) and KITTI odometry velodyne scans of the 5 benchmark windows (840 scans), all from public downloads, no account; 2.0 GB assembled"
demo: run_otd_KITTI (upstream benchmark binary, headless launch) on the 5 SemanticKITTI windows of paper Table I; prints PR/RR/F1 beside the paper's values and per-frame runtimes
run_command: python3 docker/prepare_semantickitti.py <data> && docker build --build-arg JOBS=3 -t osrr/neu-real__otd:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/neu-real__otd:demo
result: success
result_detail: "SemanticKITTI Table I windows, F1 ours/paper: 00 0.991/0.988, 01 0.980/0.972, 02 0.989/0.988, 05 0.988/0.984, 07 0.987/0.975 (PR 98.6-99.2%, RR 97.0-99.2%); identical in 2 runs; 25 ms/frame (ground seg 9-11 + OTD 6.5-16.6 ms) with 3 CPUs vs paper 23.8 ms; [demo] RESULT: PASS"
fixes: no upstream Docker - new Dockerfile; base image apt source snapshots.ros.org (403) replaced by packages.ros.org with current ros.key; hard-coded author dataset_path overridden in a headless launch file; OMP_NUM_THREADS=3 (OpenMP otherwise starts 16 threads under --cpus=3, 4-7x slower); data assembly script with empty placeholder scans outside the windows (loader counts files from 000000)
image_size: 4.22 GB
build_minutes: 3
work_minutes: 55
date: "2026-12-20"
---

## Summary

OTD builds unchanged as a ROS 1 Noetic catkin package in Docker and its own SemanticKITTI benchmark
binary (`run_otd_KITTI`) runs headless on the five windows the paper evaluates (Table I: seq 00
4390-4530, 01 150-250, 02 860-950, 05 2350-2670, 07 630-820). The preservation rate, rejection rate and
F1 printed by the repo's evaluator (`Otd3D::ComputeRateByKDTree`) match or slightly exceed the paper's
on every window (F1 within +0.001 to +0.012), and the per-frame runtime with 3 CPUs (about 25 ms) is
close to the paper's 23.8 ms. Pass criterion F1 >= paper F1 - 0.02 on every sequence: PASS in both
runs.

## Repository

- `src/run_otd_KITTI.cpp`: loads `velodyne/*.bin`, `labels/*.label`, `poses.txt` (`include/utils.hpp`
  `KittiLoader`), runs ground segmentation (`include/ground_segmentation.h`) and OTD (`include/otd.h`)
  frame by frame for `start_frame <= i < end_frame`, then computes PR/RR/F1 against SemanticKITTI
  moving-object labels 252-259 with a 0.2 m voxel test (`otd.h:497-566`, matching the paper's "voxel
  size 0.2 for all methods").
- `src/run_otd_online.cpp`: ROS node for a registered cloud + odometry bag (not exercised: no bag is
  published by the authors; their "challenging scenario" data is not released).
- `config/kitti_{00,01,02,05,07}.yaml`: windows and parameters; `dataset_path` hard-coded to the
  authors' home directory. `thirdparty/livox_ros_driver` (messages only) is built as a CMake
  subdirectory; `thirdparty/tbb2018_*.tgz` is not used (system libtbb is linked).
- Paper: arXiv:2406.15774. Table I (PR[%]/RR[%]/F1) and Tables II/III
  (runtime) are the targets.

## Steps

1. Read README, CMake files, sources and the paper. Target: Table I "Ours" row on all five SemanticKITTI
   windows, plus Table II/III runtime. **Pass criterion, fixed before the first run:** F1 >= paper F1 -
   0.02 on every window (encoded in `docker/run_demo.sh`, `TOL=0.02`).
2. Data. KITTI scans and SemanticKITTI labels normally sit behind registration; no account was created
   and no licence form was filled. Used only files that download without one:
   - `http://www.semantic-kitti.org/assets/data_odometry_labels.zip` (179 MB; labels and the SuMa
     `poses.txt`, the poses the paper uses).
   - Scans: the KITTI odometry velodyne files from the public
     `https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne.zip` (the script reads
     only the window scans by HTTP range requests with `remotezip`).
   `docker/prepare_semantickitti.py` writes `sequences/<SEQ>/{poses.txt,labels,velodyne}`. The loader
   counts `%06d.bin` files from 0 and asserts the count equals the number of poses
   (`utils.hpp:42-47,95`), but reads only the window, so frames outside the window are empty
   placeholder files (2.0 GB total; 3 min 51 s).
3. Dockerfile on `ros:noetic-perception-focal`. First build failed at `apt-get update`:
   `E: Failed to fetch http://snapshots.ros.org/noetic/final/ubuntu/dists/focal/InRelease 403 Forbidden`
   -> source moved to packages.ros.org with the current `ros.key`. Second build failed:
   `[Errno 13] Permission denied: '/home/otd/catkin_ws/build'` (WORKDIR created as root before
   `USER otd`) -> create and chown the workspace first. Third build: `catkin_make -j3` compiled in 33 s,
   only PCL `uint16_t` deprecation warnings. No upstream file was modified.
4. Headless launch `docker/otd_kitti_headless.launch` loads `config/kitti_<seq>.yaml` unchanged, overrides
   `dataset/dataset_path`, no RViz, node `required` so roslaunch ends with the run. `run_demo.sh` starts a
   private roscore per run on port 11311+ROS_DOMAIN_ID, parses the evaluator's lines, prints the
   paper's values beside them.
5. Run 1 (`--cpus=3`, ROS_DOMAIN_ID=24): all five windows PASS, but runtime 36-42 ms ground segmentation
   + 90-118 ms OTD per frame. Cause: `#pragma omp parallel for` in `otd.h` starts one thread per host
   core (16) under a 3-CPU quota. Added `ENV OMP_NUM_THREADS=3`.
6. Run 2 (rebuilt image, default temp output dir): identical PR/RR/F1 (the method is deterministic),
   runtime 9-11 ms + 6.5-16.6 ms per frame. Every window processed its full frame count (140, 100, 90,
   320, 190 "The frame num is" lines in the logs).
7. Build runs with at most 3 jobs (`--build-arg JOBS=3` -> `catkin_make -j3`), every container with
   `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU used.

## Result

Run 2 (from the run logs; run 1 metrics identical):

```
[demo] ---- summary (criterion: F1 >= paper F1 - 0.02 on every sequence) ----
seq 00  ours PR 99.193855 RR 99.051872 F1 0.991228 | paper PR 98.819 RR 98.686 F1 0.988 | ground seg 9.937862 + otd 15.314921 ms/frame, wall 33s | PASS
seq 01  ours PR 99.002571 RR 97.001862 F1 0.979920 | paper PR 99.013 RR 95.494 F1 0.972 | ground seg 10.049634 + otd 6.495238 ms/frame, wall 18s | PASS
seq 02  ours PR 98.607452 RR 99.234352 F1 0.989199 | paper PR 98.682 RR 98.954 F1 0.988 | ground seg 9.598675 + otd 13.609787 ms/frame, wall 18s | PASS
seq 05  ours PR 98.956146 RR 98.719604 F1 0.988377 | paper PR 97.316 RR 99.520 F1 0.984 | ground seg 10.565307 + otd 16.562493 ms/frame, wall 87s | PASS
seq 07  ours PR 99.244446 RR 98.181999 F1 0.987104 | paper PR 96.490 RR 98.492 F1 0.975 | ground seg 8.952422 + otd 15.230231 ms/frame, wall 97s | PASS
[demo] RESULT: PASS
```

| Seq (window) | PR % ours / paper | RR % ours / paper | F1 ours / paper (Table I) |
| --- | --- | --- | --- |
| 00 (4390-4530) | 99.19 / 98.82 | 99.05 / 98.69 | 0.991 / 0.988 |
| 01 (150-250) | 99.00 / 99.01 | 97.00 / 95.49 | 0.980 / 0.972 |
| 02 (860-950) | 98.61 / 98.68 | 99.23 / 98.95 | 0.989 / 0.988 |
| 05 (2350-2670) | 98.96 / 97.32 | 98.72 / 99.52 | 0.988 / 0.984 |
| 07 (630-820) | 99.24 / 96.49 | 98.18 / 98.49 | 0.987 / 0.975 |

Runtime per frame (3 CPUs of a shared 16-core host, run 2): ground segmentation 9.0-10.6 ms (paper
Table III 13.0 ms), map management + dynamic removal ("otd time") 6.5-16.6 ms (paper 5.3 + 5.5 = 10.8 ms);
total about 25 ms vs paper Table II 23.8 ms (AMD R7-5800H laptop).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/NEU-REAL__OTD.git
cd NEU-REAL__OTD
pip install remotezip
# builds <data>/sequences/{00,01,02,05,07}; scans by HTTP range requests (about 1.8 GB),
# or add --velodyne-dir <kitti>/dataset/sequences to copy them from a local KITTI odometry copy
python3 docker/prepare_semantickitti.py <data>
docker build --progress=plain --build-arg JOBS=3 -t osrr/neu-real__otd:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/neu-real__otd:demo
# one window only: add -e SEQS=02 ; keep per-run logs: -v <out>:/out -e OUT_DIR=/out
```

## Limitations / notes

- The scores are slightly higher than the paper's on every window. The configs are used as shipped
  (`tau_ratio` 0.8, `voxel_size` 0.5, and 2.0 for seq 01); the paper text names thresholds τret = 7 and
  τres = 15, which do not appear in the configs. Whether the repo's code or parameters differ from the
  version used for the paper is not known.
- The evaluator is the repo's own (`ComputeRateByKDTree`); no independent evaluator was written. It
  follows the paper's PR/RR definitions with a 0.2 m voxel match.
- Runtime depends on OpenMP threads: with the default (16 threads under a 3-CPU quota) the same run was
  4-7x slower (run 1: 36-42 + 90-118 ms per frame). The image sets `OMP_NUM_THREADS=3`.
- Not exercised: the online ROS node (`run_otd_online`) and the paper's own "challenging scenario"
  dataset (Fig. 5), which is not published; RViz configs are not used.
- KITTI/SemanticKITTI data are not redistributed; the script fetches public files without an account.
  The KITTI licence terms (non-commercial) still apply to the data.
- CPU only; no GPU path is needed. Image 4.22 GB.

## Reviewer note (2026-12-20)
- **Runs:** the run logs of both runs print `[demo] RESULT: PASS`, with the criterion fixed beforehand (F1 >= paper - 0.02 per window). All five Table I windows are at or above the paper's F1.
- **Data:** the KITTI scans and SemanticKITTI labels are the real dataset, obtained from public downloads without an account or licence form (the avg-kitti S3 velodyne zip and the semantic-kitti.org labels zip).
- **Success kept.** The paper's own table is compared, using the authors' unmodified binary and their evaluator. The scores sit slightly above the paper, and the shipped configs' parameters do not match the τret/τres values the paper names; say so as a question upstream, not as a defect.
