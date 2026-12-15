#!/usr/bin/env python3
"""Convert a Unitree Go2/G1 ROS 2 bag into the folder layout read by rgbd_inertial.

Same output as script/tools/parse_ros2_bag.py + the association step of
script/run_orbslam/RGBD-Inertial/script/run_rgbd_vi_go2.py, but without ROS/cv_bridge
(rosbags only) and with an optional frame limit:

  <out>/color/<ms>.png  <out>/depth/<ms>.png  <out>/imu/imu.txt  <out>/imu/odom.txt
  <out>/associate.txt   (timestamps in milliseconds, 4 decimals)
"""
import argparse
import os
from pathlib import Path

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

# Topic suffixes: the Go2 bags use a /camera/camera/... namespace, parse_ros2_bag.py /camera/...
COLOR_TOPIC = "/color/image_raw"
DEPTH_TOPIC = "/aligned_depth_to_color/image_raw"
IMU_TOPIC = "/camera/imu"
ODOM_TOPIC = "/robot_odom"
KINDS = {COLOR_TOPIC: "color", DEPTH_TOPIC: "depth", IMU_TOPIC: "imu", ODOM_TOPIC: "odom"}


def topic_kind(topic):
    for suffix, kind in KINDS.items():
        if topic.endswith(suffix):
            return kind
    return None


def stamp_ms(msg):
    return float(msg.header.stamp.sec) * 1e3 + float(msg.header.stamp.nanosec) * 1e-6


def image_to_array(msg):
    enc = msg.encoding.lower()
    if enc in ("rgb8", "bgr8"):
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * 3]
        arr = arr.reshape(msg.height, msg.width, 3)
        return arr[:, :, ::-1] if enc == "rgb8" else arr  # stored as BGR like cv_bridge bgr8
    if enc in ("16uc1", "mono16"):
        dtype = np.dtype(">u2") if msg.is_bigendian else np.dtype("<u2")
        arr = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // 2)[:, : msg.width]
        return arr.astype(np.uint16)
    raise ValueError(f"unsupported encoding {msg.encoding}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", help="rosbag2 directory")
    ap.add_argument("out", help="output directory")
    ap.add_argument("--max-frames", type=int, default=0, help="stop after N color frames (0 = all)")
    args = ap.parse_args()

    out = Path(args.out)
    for sub in ("color", "depth", "imu"):
        (out / sub).mkdir(parents=True, exist_ok=True)

    typestore = get_typestore(Stores.ROS2_HUMBLE)
    n_color = n_depth = n_imu = n_odom = 0
    color_ts, depth_ts = set(), set()
    last_color_ms = None
    with AnyReader([Path(args.bag)], default_typestore=typestore) as reader, \
            open(out / "imu" / "imu.txt", "w", encoding="utf-8") as imu_f, \
            open(out / "imu" / "odom.txt", "w", encoding="utf-8") as odom_f:
        print("[convert] topics:", sorted({c.topic for c in reader.connections}), flush=True)
        conns = [c for c in reader.connections if topic_kind(c.topic)]
        print("[convert] using:", sorted(c.topic for c in conns), flush=True)
        for conn, _, raw in reader.messages(connections=conns):
            kind = topic_kind(conn.topic)
            msg = reader.deserialize(raw, conn.msgtype)
            t = stamp_ms(msg)
            if last_color_ms is not None and t > last_color_ms + 1000.0:
                break  # frame limit reached and one second of trailing IMU/odom written
            if kind == "color":
                if args.max_frames and n_color >= args.max_frames:
                    last_color_ms = last_color_ms or t
                    continue
                cv2.imwrite(str(out / "color" / f"{t:.4f}.png"), image_to_array(msg))
                color_ts.add(round(t, 4))
                n_color += 1
            elif kind == "depth":
                cv2.imwrite(str(out / "depth" / f"{t:.4f}.png"), image_to_array(msg))
                depth_ts.add(round(t, 4))
                n_depth += 1
            elif kind == "imu":
                a, g = msg.linear_acceleration, msg.angular_velocity
                imu_f.write(f"{t:.4f},{a.x},{a.y},{a.z},{g.x},{g.y},{g.z}\n")
                n_imu += 1
            elif kind == "odom":
                lin, ang = msg.twist.twist.linear, msg.twist.twist.angular
                odom_f.write(f"{t:.4f},{lin.x},{lin.y},{lin.z},{ang.x},{ang.y},{ang.z}\n")
                n_odom += 1

    frames = sorted(color_ts & depth_ts)
    with open(out / "associate.txt", "w", encoding="utf-8") as f:
        for t in frames:
            f.write(f"{t:.4f} color/{t:.4f}.png depth/{t:.4f}.png\n")
    print(f"[convert] color={n_color} depth={n_depth} imu={n_imu} odom={n_odom} "
          f"associated={len(frames)}", flush=True)
    if not os.path.getsize(out / "associate.txt"):
        raise SystemExit("[convert] no associated RGB-D frames")


if __name__ == "__main__":
    main()
