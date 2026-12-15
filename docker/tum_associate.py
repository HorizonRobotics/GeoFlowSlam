#!/usr/bin/env python3
"""Write associate.txt for a TUM RGB-D sequence (greedy nearest match, max 0.0333 s),
the same rule as script/run_orbslam/RGBD/scripts/run_rgbd_tum.py."""
import sys


def read_list(path):
    out = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            parts = line.split()
            if len(parts) >= 2 and not line.startswith("#"):
                out[float(parts[0])] = parts[1]
    return out


def main(seq_dir, out_path, max_diff=0.0333):
    rgb = read_list(f"{seq_dir}/rgb.txt")
    depth = read_list(f"{seq_dir}/depth.txt")
    cands = sorted((abs(a - b), a, b) for a in rgb for b in depth if abs(a - b) < max_diff)
    used_a, used_b, matches = set(), set(), []
    for _, a, b in cands:
        if a not in used_a and b not in used_b:
            used_a.add(a)
            used_b.add(b)
            matches.append((a, b))
    matches.sort()
    with open(out_path, "w", encoding="utf-8") as f:
        for a, b in matches:
            f.write(f"{a:.6f} {rgb[a]} {depth[b]}\n")
    print(f"[associate] {len(matches)} RGB-D pairs")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
