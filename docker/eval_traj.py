#!/usr/bin/env python3
"""Trajectory statistics and ATE for GeoFlow-SLAM TUM-format outputs.

  eval_traj.py ate  <estimate> <groundtruth> [--max-dt 0.02]
      RMSE of the absolute trajectory error after a rigid (SE(3), no scale) Umeyama
      alignment, as in the TUM RGB-D benchmark's evaluate_ate.py.
  eval_traj.py stats <estimate>
      number of poses, duration, path length, start-to-end distance.
Prints a single machine-readable line starting with "[eval]".
"""
import argparse

import numpy as np


def load_tum(path):
    rows = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            parts = line.replace(",", " ").split()
            if len(parts) >= 8 and not parts[0].startswith("#"):
                rows.append([float(v) for v in parts[:8]])
    return np.array(rows).reshape(-1, 8)


def associate(t_est, t_gt, max_dt):
    idx = np.searchsorted(t_gt, t_est)
    pairs = []
    for i, j in enumerate(idx):
        cands = [k for k in (j - 1, j) if 0 <= k < len(t_gt)]
        if not cands:
            continue
        k = min(cands, key=lambda c: abs(t_gt[c] - t_est[i]))
        if abs(t_gt[k] - t_est[i]) < max_dt:
            pairs.append((i, k))
    return np.array(pairs, dtype=int).reshape(-1, 2)


def align_rigid(src, dst):
    """R, t minimising ||R src + t - dst|| (Umeyama without scale)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    cov = (dst - mu_d).T @ (src - mu_s) / len(src)
    u, _, vt = np.linalg.svd(cov)
    s = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        s[2, 2] = -1
    rot = u @ s @ vt
    return rot, mu_d - rot @ mu_s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["ate", "stats"])
    ap.add_argument("estimate")
    ap.add_argument("groundtruth", nargs="?")
    ap.add_argument("--max-dt", type=float, default=0.02)
    args = ap.parse_args()

    est = load_tum(args.estimate)
    if len(est) and est[0, 0] > 1e11:  # rgbd_inertial keeps the bag's millisecond stamps
        est[:, 0] /= 1e3
    if args.mode == "stats":
        p = est[:, 1:4]
        length = float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0
        dur = float(est[-1, 0] - est[0, 0]) if len(est) else 0.0
        end = float(np.linalg.norm(p[-1] - p[0])) if len(p) else 0.0
        print(f"[eval] poses={len(est)} duration_s={dur:.1f} path_m={length:.2f} start_end_m={end:.3f}")
        return

    gt = load_tum(args.groundtruth)
    gt = gt[np.argsort(gt[:, 0])]
    pairs = associate(est[:, 0], gt[:, 0], args.max_dt)
    if len(pairs) < 3:
        raise SystemExit("[eval] too few associated poses")
    src, dst = est[pairs[:, 0], 1:4], gt[pairs[:, 1], 1:4]
    rot, trans = align_rigid(src, dst)
    err = np.linalg.norm((rot @ src.T).T + trans - dst, axis=1)
    rmse = float(np.sqrt(np.mean(err ** 2)))
    print(f"[eval] matched={len(pairs)}/{len(est)} ate_rmse_m={rmse:.4f} "
          f"ate_mean_m={err.mean():.4f} ate_max_m={err.max():.4f}")


if __name__ == "__main__":
    main()
