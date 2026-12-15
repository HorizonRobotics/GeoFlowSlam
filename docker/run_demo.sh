#!/usr/bin/env bash
# Headless GeoFlow-SLAM demo (see the Dockerfile header for usage).
#
# Looks in DATA_DIR (default /data) for
#   rgbd_dataset_freiburg1_xyz/          TUM RGB-D fr1/xyz (paper Table VI, RGB-D mode, r+o+i+d)
#   rosbag2_2024_12_06-10_35_09/         Go2 Seq1 ROS 2 bag (paper Table I, RGB-D + IMU + legged odom)
# and runs every sequence it finds. Override with GEOFLOW_TUM_SEQ / GEOFLOW_SEQ.
# Prints "[demo] RESULT: PASS" when every run produced a trajectory that meets its check.
set -u

ROOT=/opt/geoflow
DATA_DIR=${DATA_DIR:-/data}
TUM_SEQ=${GEOFLOW_TUM_SEQ:-rgbd_dataset_freiburg1_xyz}
GO2_SEQ=${GEOFLOW_SEQ:-rosbag2_2024_12_06-10_35_09}
MAX_FRAMES=${GEOFLOW_MAX_FRAMES:-0}
TUM_CONFIG=${GEOFLOW_TUM_CONFIG:-$ROOT/script/run_orbslam/RGBD/config/TUM/tum1/tum_icp_op_lidar.yaml}
GO2_CONFIG=${GEOFLOW_CONFIG:-$ROOT/script/run_orbslam/RGBD-Inertial/config/go2_op_icp_lidar_indoor1.yaml}
TUM_ATE_MAX=${GEOFLOW_TUM_ATE_MAX:-0.03}
LIDAR_CFG=$ROOT/script/run_orbslam/RGBD-Inertial/config/lidar_d435i.yaml
VOC=$ROOT/Vocabulary/ORBvoc.txt
WORK=${GEOFLOW_WORK:-$(mktemp -d)}
mkdir -p "$WORK"
echo "[demo] work dir: $WORK"

# Headless copy of an upstream settings file: no Pangolin window, no real-time pacing,
# and an absolute path to the depth-feature ("lidar") settings used by the ICP/depth terms.
make_cfg() {
    local src=$1 dst=$2 key val
    cp "$src" "$dst"
    [ -n "$(tail -c1 "$dst")" ] && echo >> "$dst"   # some upstream yaml files lack a final newline
    for kv in "UseViewer=0" "DelayScale=0" "LidarMapping.ConfigFile=\"$LIDAR_CFG\""; do
        key=${kv%%=*}; val=${kv#*=}
        if grep -q "^${key}:" "$dst"; then
            sed -i "s|^${key}:.*|${key}: ${val}|" "$dst"
        else
            printf '%s: %s\n' "$key" "$val" >> "$dst"
        fi
    done
    # The TUM configs predate keys the current code reads unconditionally: without
    # T_odom_w, Settings converts an empty cv::Mat and the program segfaults.
    if ! grep -q "^ICPMethod:" "$dst"; then
        echo 'ICPMethod: "GICP"' >> "$dst"
    fi
    if ! grep -q "^T_odom_w:" "$dst"; then
        printf 'T_odom_w: !!opencv-matrix\n   rows: 3\n   cols: 3\n   dt: f\n   data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n' >> "$dst"
    fi
}

summary() {
    grep -E "^(total time|median tracking time|mean tracking time|tracking lost count|all image count)" "$1"
}

status=0
ran=0

if [ -f "$DATA_DIR/$TUM_SEQ/rgb.txt" ]; then
    ran=$((ran + 1))
    echo "[demo] === TUM RGB-D $TUM_SEQ, $(basename "$TUM_CONFIG") (RGB-D mode) ==="
    seq="$WORK/$TUM_SEQ"
    mkdir -p "$seq"
    ln -sfn "$DATA_DIR/$TUM_SEQ/rgb" "$seq/rgb"
    ln -sfn "$DATA_DIR/$TUM_SEQ/depth" "$seq/depth"
    python3 "$ROOT/docker/tum_associate.py" "$DATA_DIR/$TUM_SEQ" "$seq/associate.txt"
    make_cfg "$TUM_CONFIG" "$WORK/tum.yaml"
    (cd "$WORK" && "$ROOT/Examples/RGB-D/rgbd_tum" "$VOC" "$WORK/tum.yaml" "$seq" "$seq/associate.txt") \
        > "$WORK/tum_run.log" 2>&1
    echo "[demo] rgbd_tum exit code $?"
    summary "$WORK/tum_run.log"
    traj=$(ls -t "$seq"/CameraTrajectory*.txt 2>/dev/null | head -1)
    if [ -n "$traj" ]; then
        echo "[demo] trajectory: $traj"
        line=$(python3 "$ROOT/docker/eval_traj.py" ate "$traj" "$DATA_DIR/$TUM_SEQ/groundtruth.txt")
        echo "$line"
        ate=$(echo "$line" | sed -n 's/.*ate_rmse_m=\([0-9.]*\).*/\1/p')
        if python3 -c "import sys; sys.exit(0 if float('${ate:-9}') <= $TUM_ATE_MAX else 1)"; then
            echo "[demo] TUM check: ATE ${ate} m <= ${TUM_ATE_MAX} m (paper Table VI fr1/xyz: 0.0101 m)"
        else
            echo "[demo] TUM check FAILED: ATE ${ate:-n/a} m > ${TUM_ATE_MAX} m"; status=1
        fi
    else
        echo "[demo] TUM check FAILED: no trajectory written"; tail -20 "$WORK/tum_run.log"; status=1
    fi
fi

if [ -f "$DATA_DIR/$GO2_SEQ/metadata.yaml" ]; then
    ran=$((ran + 1))
    echo "[demo] === Go2 $GO2_SEQ, $(basename "$GO2_CONFIG") (RGB-D + IMU + legged odometry) ==="
    seq="$WORK/$GO2_SEQ"
    python3 "$ROOT/docker/bag_to_geoflow.py" "$DATA_DIR/$GO2_SEQ" "$seq" --max-frames "$MAX_FRAMES" || status=1
    make_cfg "$GO2_CONFIG" "$WORK/go2.yaml"
    (cd "$WORK" && "$ROOT/Examples/RGB-D-Inertial/rgbd_inertial" "$VOC" "$WORK/go2.yaml" "$seq" "$seq/associate.txt") \
        > "$WORK/go2_run.log" 2>&1
    echo "[demo] rgbd_inertial exit code $?"
    summary "$WORK/go2_run.log"
    traj=$(ls -t "$seq"/CameraTrajectory*.txt 2>/dev/null | head -1)
    nframes=$(wc -l < "$seq/associate.txt")
    if [ -n "$traj" ]; then
        echo "[demo] trajectory: $traj"
        line=$(python3 "$ROOT/docker/eval_traj.py" stats "$traj")
        echo "$line"
        poses=$(echo "$line" | sed -n 's/.*poses=\([0-9]*\).*/\1/p')
        if [ "${poses:-0}" -ge $((nframes * 8 / 10)) ]; then
            echo "[demo] Go2 check: ${poses} poses for ${nframes} RGB-D frames (>= 80%)"
        else
            echo "[demo] Go2 check FAILED: ${poses:-0} poses for ${nframes} RGB-D frames"; status=1
        fi
    else
        echo "[demo] Go2 check FAILED: no trajectory written"; tail -20 "$WORK/go2_run.log"; status=1
    fi
fi

if [ "$ran" -eq 0 ]; then
    echo "[demo] no data found in $DATA_DIR (expected $TUM_SEQ/ and/or $GO2_SEQ/)"
    status=1
fi
if [ "$status" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$status"
