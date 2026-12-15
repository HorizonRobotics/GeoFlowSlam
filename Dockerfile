# GeoFlow-SLAM (IROS 2025) -- RGB-D + IMU + legged-odometry SLAM, CPU only, headless.
#
# Build (3 parallel jobs):
#   docker build --progress=plain -t osrr/horizonrobotics__geoflowslam:demo .
#
# Demo: run GeoFlow-SLAM (OF + ICP + legged odometry) on Go2 Seq1 of the authors'
# Unitree Legged Robotic Dataset (rosbag2_2024_12_06-10_35_09.zip, 911 MB, Google Drive).
# Download and unzip it once on the host, then mount the folder that contains the
# unzipped rosbag directory:
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#       -v <data>:/data osrr/horizonrobotics__geoflowslam:demo
# The entry script converts the ROS 2 bag (rosbags, no ROS install needed) into
# color/ depth/ imu/imu.txt imu/odom.txt + associate.txt in a writable work dir
# (GEOFLOW_WORK, default: a tempfile directory), runs Examples/RGB-D-Inertial/rgbd_inertial
# with a headless copy of go2_op_icp_lidar_indoor1.yaml, and prints
#   [demo] RESULT: PASS|FAIL
# Options (environment): GEOFLOW_SEQ (bag folder name), GEOFLOW_MAX_FRAMES (0 = all),
# GEOFLOW_CONFIG (yaml), GEOFLOW_WORK (output dir, e.g. a mounted folder to keep results).
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates curl unzip \
        libopencv-dev libeigen3-dev libboost-filesystem-dev libboost-system-dev \
        libboost-serialization-dev libglew-dev libceres-dev libpcl-dev libssl-dev \
        libgl1-mesa-dev libegl1-mesa-dev libwayland-dev libxkbcommon-dev wayland-protocols \
        libepoxy-dev libomp-dev \
        python3 python3-pip python3-numpy python3-scipy python3-opencv \
    && rm -rf /var/lib/apt/lists/*

# Pangolin (viewer library; the viewer itself is disabled at run time with UseViewer: 0)
RUN git clone --depth 1 -b v0.8 https://github.com/stevenlovegrove/Pangolin.git /tmp/Pangolin \
    && cmake -S /tmp/Pangolin -B /tmp/Pangolin/build -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF \
    && cmake --build /tmp/Pangolin/build -j3 && cmake --install /tmp/Pangolin/build \
    && rm -rf /tmp/Pangolin && ldconfig

# rosbags: ROS 2 bag reader without a ROS installation
RUN pip3 install "rosbags==0.10.4"

WORKDIR /opt/geoflow
COPY CMakeLists.txt build.sh ./
COPY include include
COPY src src
COPY Thirdparty Thirdparty
COPY Examples Examples
COPY Vocabulary Vocabulary
COPY script script

# Vocabulary/ORBvoc.txt.tar.gz is a Git LFS object whose download failed (HTTP 404) when this was built;
# the identical file (same sha256 as the LFS pointer) ships with upstream ORB-SLAM3.
RUN curl -fsSL -o /tmp/ORBvoc.txt.tar.gz \
        https://github.com/UZ-SLAMLab/ORB_SLAM3/raw/4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4/Vocabulary/ORBvoc.txt.tar.gz \
    && echo "ff2d0e82a69a8f4c5c002e3a0dff82a00e5872e1659fac1b996f41166b92693b  /tmp/ORBvoc.txt.tar.gz" | sha256sum -c - \
    && tar -xzf /tmp/ORBvoc.txt.tar.gz -C Vocabulary && rm /tmp/ORBvoc.txt.tar.gz

# Third-party libraries (as in build.sh), then GeoFlow-SLAM itself (viewer ON, async ON, OpenMP ON)
RUN for d in DBoW2 g2o small_gicp; do \
        cmake -S Thirdparty/$d -B Thirdparty/$d/build -DCMAKE_BUILD_TYPE=Release && \
        cmake --build Thirdparty/$d/build -j3 || exit 1; \
    done \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_VIEWER=ON -DENABLE_ASYNC=ON \
        -DENABLE_OMP=ON -DREGISTER_TIMES=OFF \
    && cmake --build build -j3 --target rgbd_inertial rgbd_tum \
    && rm -rf build

COPY docker docker
RUN useradd -m -u 1000 slam
USER slam
CMD ["bash", "/opt/geoflow/docker/run_demo.sh"]
