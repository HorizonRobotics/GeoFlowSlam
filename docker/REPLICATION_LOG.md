---
venue: IROS
year: 2025
repo: HorizonRobotics__GeoFlowSlam
url: https://github.com/HorizonRobotics/GeoFlowSlam
commit: 40c89ab
paper: "GeoFlow-SLAM: A Robust Tightly-Coupled RGBD-Inertial and Legged Odometry Fusion SLAM for Dynamic Legged Robotics"
languages: C++, Python
ros: none (ROS 2 node in Examples/ROS2 not built; bags read with rosbags)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/bag_to_geoflow.py, docker/tum_associate.py, docker/eval_traj.py
base_image: ubuntu:22.04
gpu_required: "no"
data: downloaded TUM RGB-D fr1/xyz (448 MB) and the authors' Go2 Seq1 bag rosbag2_2024_12_06-10_35_09.zip (911 MB zip, 4.3 GB MCAP, Google Drive)
demo: TUM fr1/xyz with rgbd_tum (optical flow + GICP + depth-to-map, RGB-D mode) and ATE vs ground truth; Go2 Seq1 bag converted with rosbags and run through rgbd_inertial (RGB-D + IMU + legged odometry, go2_op_icp_lidar_indoor1.yaml)
run_command: docker build --progress=plain -t osrr/horizonrobotics__geoflowslam:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/horizonrobotics__geoflowslam:demo
result: partial
result_detail: "TUM fr1/xyz ATE 0.0109 m vs paper Table VI 0.0101 m, 0 tracking losses; Go2 Seq1 (paper Table I, ours 0.0947 m) runs end to end with 609 poses for 654 RGB-D frames, 37 m path, no reset, but its LIO-SAM ground truth is not released so ATE cannot be checked; ~110 ms/frame on 3 CPUs vs 24.9 ms in Table II"
fixes: Vocabulary/ORBvoc.txt.tar.gz is an LFS pointer whose object returns 404 (fetched the identical file, same sha256, from ORB-SLAM3); Go2 bags use /camera/camera/... topics and parse_ros2_bag.py needs ROS cv_bridge (rosbags-only converter in docker/); TUM configs lack T_odom_w and ICPMethod and segfault with the current Settings.cc (defaults appended to a copy); one TUM yaml has no final newline (appended keys broke parsing); configs copied with UseViewer 0, DelayScale 0 and an absolute LidarMapping.ConfigFile
image_size: 3.28 GB
build_minutes: 12
work_minutes: 75
date: "2026-12-15"
---

## Summary

GeoFlow-SLAM is an ORB-SLAM3 fork for legged robots. It adds dual-stream optical-flow tracking, GICP
relative-pose constraints, depth-to-map point-to-plane constraints, and a legged-odometry/PnP/GICP initial
pose that copes with distorted IMU data. It builds in an Ubuntu 22.04 image without changes to the source:
apt packages, Pangolin v0.8 built from source, and the vocabulary fetched from ORB-SLAM3 because the repo's
LFS object is gone. The work was CPU-only: `--cpus=3`, `-j3` builds, and `NVIDIA_VISIBLE_DEVICES=void` on
every run. The demo runs two sequences:

- **TUM RGB-D fr1/xyz**, using the authors' `tum1/tum_icp_op_lidar.yaml` (r+o+i+d, RGB-D mode): ATE RMSE
  **0.0109 m**, against **0.0101 m** in the paper's Table VI (ORB-SLAM3: 0.0105 m). There were no tracking
  losses over 742 frames.
- **Go2 Seq1** (`rosbag2_2024_12_06-10_35_09`, the authors' released bag), using
  `go2_op_icp_lidar_indoor1.yaml` (optical flow, GICP, IMU and legged odometry): 609 poses for 654 associated
  RGB-D frames over 80 s, about 37 m of path, and no reset (12 short "lost for a short time" events
  recovered). The paper's Go2/G1 ground truth comes from an enhanced LIO-SAM run on the XT16/Mid360 LiDAR and
  is not published, so the Table I ATE (0.0947 m for Seq1) cannot be checked.

The result is `partial`. The paper's headline legged-robot results (Table I) cannot be evaluated, so only the
TUM number is reproduced.

## Repository

- C++17 library (`src/`, `include/`) plus Thirdparty libraries (DBoW2, g2o, Sophus, GMS, small_gicp).
- Offline runners in `Examples/`, with prebuilt binaries tracked in git. The Docker build rebuilds them.
- Per-dataset YAML configs and driver scripts with hard-coded author paths in `script/run_orbslam/`.
- A ROS 2 bag parser (`script/tools/parse_ros2_bag.py`, which needs ROS cv_bridge) and evaluators.
- No Dockerfile, no tests. Dependencies: OpenCV, Eigen, Boost, GLEW, Ceres, PCL, Pangolin, OpenSSL.
- Dataset: a public Google Drive folder ("unitree_legged_robotic_datasets"). It holds Go2 Seq1–Seq4 as
  zipped MCAP bags (0.9–2.0 GB zips) plus intrinsics/extrinsics text files. The README also lists G1 Seq5–8,
  but those bags were not in the folder. There is no ground truth.

## Steps

1. Read the README, `build.sh`, `CMakeLists.txt`, the run scripts and `rgbd_inertial.cc`. Image/IMU/odom
   timestamps are in milliseconds, and the IMU and odometry are read from `imu/imu.txt` and `imu/odom.txt`.
2. `Vocabulary/ORBvoc.txt.tar.gz` is a 133-byte LFS pointer, and `media.githubusercontent.com` returns
   HTTP 404 for it. ORB-SLAM3's `Vocabulary/ORBvoc.txt.tar.gz` at commit 4452a3c has exactly the pointer's
   sha256 (`ff2d0e82…`). The Dockerfile downloads that file and verifies the checksum.
   (Re-checked on 2026-12-15 while preparing the pull request: the LFS object now downloads from the
   upstream repository, so the earlier 404 was probably temporary.)
3. Downloaded Go2 Seq1 (911 MB zip, 4.3 GB MCAP, 87 s). Its topics are `/camera/camera/color/image_raw`,
   `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/imu`, `/robot_odom`, `/robot_imu` and
   `/rslidar_points`. The upstream parser expects `/camera/...` and imports cv_bridge, so I wrote
   `docker/bag_to_geoflow.py`, which uses rosbags 0.10.4 only, matches topics by suffix, and writes the same
   layout plus `associate.txt`. Result: 1353 color, 692 depth, 17201 IMU, 43031 odometry messages, and 654
   associated RGB-D frames.
4. Extracted the paper text from arXiv. The Go2/G1 ground truth is from an enhanced LIO-SAM and is not
   released. To get a checkable number I added TUM fr1/xyz, which is in Table VI.
5. Dockerfile: ubuntu:22.04, apt dependencies, Pangolin v0.8, DBoW2/g2o/small_gicp, then the `rgbd_inertial`
   and `rgbd_tum` targets (viewer/async/OpenMP ON, `-j3`). The first build took about 11 min and compiled
   without errors (warnings only).
6. First TUM run: `Bad format of floating-point constant` at line 103. `tum_icp_op_lidar.yaml` has no final
   newline, so the appended `UseViewer: 0` landed on the same line as the last value. Fixed by adding a
   newline before appending.
7. Second TUM run: segfault right after `T_odom_w optional parameter does not exist...`. `Settings.cc`
   converts the missing matrix (an empty `cv::Mat`) without checking it. The TUM configs predate this key,
   so the demo's config copy now appends an identity `T_odom_w` and `ICPMethod: "GICP"` when they are missing.
   After that it ran: ATE 0.0109 m.
8. Go2 run: 609 poses. `eval_traj.py` was changed to convert the millisecond stamps in the output.
9. Rebuilt with source directories copied before `docker/`, so script edits no longer trigger a
   recompilation. The final default run (with no mounts other than the data) passed both checks.

## Result

Final run (`docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/horizonrobotics__geoflowslam:demo`):

```
[demo] === TUM RGB-D rgbd_dataset_freiburg1_xyz, tum_icp_op_lidar.yaml (RGB-D mode) ===
[associate] 793 RGB-D pairs
[demo] rgbd_tum exit code 134
total time: 81.845
median tracking time: 0.103
mean tracking time: 0.110303
tracking lost count: 0
all image count: 742
[eval] matched=748/750 ate_rmse_m=0.0109 ate_mean_m=0.0094 ate_max_m=0.0379
[demo] TUM check: ATE 0.0109 m <= 0.03 m (paper Table VI fr1/xyz: 0.0101 m)
[demo] === Go2 rosbag2_2024_12_06-10_35_09, go2_op_icp_lidar_indoor1.yaml (RGB-D + IMU + legged odometry) ===
[convert] color=1353 depth=692 imu=17201 odom=43031 associated=654
[demo] rgbd_inertial exit code 134
total time: 75.75493639258957046
tracking lost count: 0
[demo] trajectory: /tmp/tmp.SvMZxpnFgE/rosbag2_2024_12_06-10_35_09/CameraTrajectory_OF_ICP.txt
[eval] poses=609 duration_s=80.2 path_m=37.45 start_end_m=2.909
[demo] Go2 check: 609 poses for 654 RGB-D frames (>= 80%)
[demo] RESULT: PASS
```

An earlier identical Go2 run gave 608 poses, a 35.4 m path and 1.5 m start-to-end distance. The async,
multithreaded pipeline is not deterministic.

| Sequence | Metric | Paper | Here |
|---|---|---|---|
| TUM fr1/xyz (RGB-D, r+o+i+d) | ATE RMSE | 0.0101 m (Table VI) | 0.0109 m |
| Go2 Seq1 (RGB-D+IMU+odom) | ATE | 0.0947 m (Table I) | not computable (no GT released); ran without reset |
| Go2 Seq1 | time/frame | 24.9 ms on i9-13900H (Table II) | ~116 ms (75.8 s / 654 frames, 3 CPUs) |

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HorizonRobotics__GeoFlowSlam.git
cd HorizonRobotics__GeoFlowSlam
docker build --progress=plain -t osrr/horizonrobotics__geoflowslam:demo .
# data (either or both):
mkdir -p <data> && cd <data>
curl -LO https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_xyz.tgz && tar xzf rgbd_dataset_freiburg1_xyz.tgz
# Go2 Seq1: rosbag2_2024_12_06-10_35_09.zip from the Google Drive folder linked in the README
# (https://drive.google.com/drive/folders/112ynmzKfDfqIze5Fj5eD70TfxVnSj35t), then
mkdir rosbag2_2024_12_06-10_35_09 && unzip rosbag2_2024_12_06-10_35_09.zip -d rosbag2_2024_12_06-10_35_09
cd -
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/horizonrobotics__geoflowslam:demo
# keep outputs: add -v <out>:/work -e GEOFLOW_WORK=/work (writable by uid 1000)
```

## Limitations / notes

- The Go2/G1 results (Table I, the paper's main claim) cannot be checked because the LIO-SAM ground truth
  is not released. The G1 bags (Seq5–8) are listed in the dataset README but are not in the Drive folder.
  Only Seq1 was run; Seq2–4 are 1.5–2.0 GB zips.
- Both runners abort with `terminate called without an active exception` (exit 134) during teardown, after
  every output file has been written (a thread is not joined in shutdown). The demo checks the written
  trajectory, not the exit code.
- `rgbd_inertial` reports `all image count` twice the frame count and a median tracking time of 0:
  `vTimesTrack.resize(nImages)` is followed by `emplace_back`. The printed mean is therefore halved, and the
  per-frame time in the table is computed from total time / frames instead.
- The Go2 config's "lidar" name is misleading: `UsePointCloudObs: 0`, so the output is `CameraTrajectory_OF_ICP.txt`.
  The XT16 point cloud is not used by the SLAM.
- The pass threshold for TUM (0.03 m) was set before the first successful run. The Go2 check only requires
  that at least 80% of RGB-D frames get a pose.
- CPU only. No GPU is needed or used. Running time is 4–5× the paper's on 3 cores.

## Reviewer note (2026-12-15)
Partial confirmed. TUM fr1/xyz is close to the paper (ATE 0.0109 m vs 0.0101 m in Table VI), but the paper's main legged-robot results (Table I) cannot be checked: Go2 Seq1 runs end to end, but its LIO-SAM ground truth is not released. Only Seq1 of the Go2 sequences was run, and the G1 sequences are not in the released data. Run time is about 4.5 times the paper's because this run used 3 CPUs.
