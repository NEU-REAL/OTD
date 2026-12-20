#!/usr/bin/env python3
"""Assemble the SemanticKITTI benchmark windows used by OTD (paper Table I).

For every sequence the script writes <out>/sequences/<SEQ>/ with
  poses.txt              SuMa poses from the SemanticKITTI label archive
  labels/<idx>.label     labels of the frames inside the window
  velodyne/<idx>.bin     scans of the frames inside the window
Frames outside the window get empty placeholder files, because the OTD loader
(include/utils.hpp) counts files from 000000 and requires as many scans as poses;
it reads only the frames between start_frame and end_frame.

Sources (no account needed):
  --labels   path or URL of data_odometry_labels.zip (semantic-kitti.org, 179 MB)
  --velodyne-dir  optional local KITTI odometry folder (dataset/sequences/...) to copy scans from
  otherwise scans are read by HTTP range requests from the KITTI odometry velodyne zip
  (--velodyne-zip-url, needs the "remotezip" Python package).
"""
import argparse
import os
import shutil
import zipfile

LABELS_URL = "http://www.semantic-kitti.org/assets/data_odometry_labels.zip"
VELO_URL = "https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne.zip"
# Windows from config/kitti_<seq>.yaml and the paper (Sec. V-B): end frame exclusive in run_otd_KITTI.cpp
WINDOWS = {"00": (4390, 4530), "01": (150, 250), "02": (860, 950), "05": (2350, 2670), "07": (630, 820)}


def open_labels(src):
    if src.startswith("http"):
        from remotezip import RemoteZip
        return RemoteZip(src)
    return zipfile.ZipFile(src)


def touch(path):
    with open(path, "wb"):
        pass


def copy_member(zf, name, dst):
    with zf.open(name) as fsrc, open(dst, "wb") as fdst:
        shutil.copyfileobj(fsrc, fdst)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--seqs", default="00 01 02 05 07")
    ap.add_argument("--labels", default=LABELS_URL)
    ap.add_argument("--velodyne-dir", default=None)
    ap.add_argument("--velodyne-zip-url", default=VELO_URL)
    args = ap.parse_args()

    lab = open_labels(args.labels)
    velo_zip = None
    for seq in args.seqs.split():
        start, end = WINDOWS[seq]
        root = os.path.join(args.out, "sequences", seq)
        os.makedirs(os.path.join(root, "velodyne"), exist_ok=True)
        os.makedirs(os.path.join(root, "labels"), exist_ok=True)
        copy_member(lab, f"dataset/sequences/{seq}/poses.txt", os.path.join(root, "poses.txt"))
        with open(os.path.join(root, "poses.txt")) as f:
            n = sum(1 for line in f if line.strip())
        for i in range(n):
            vdst = os.path.join(root, "velodyne", f"{i:06d}.bin")
            ldst = os.path.join(root, "labels", f"{i:06d}.label")
            inside = start <= i < end
            if not inside:
                for p in (vdst, ldst):
                    if not os.path.exists(p):
                        touch(p)
                continue
            if not (os.path.exists(ldst) and os.path.getsize(ldst) > 0):
                copy_member(lab, f"dataset/sequences/{seq}/labels/{i:06d}.label", ldst)
            if os.path.exists(vdst) and os.path.getsize(vdst) > 0:
                continue
            local = None
            if args.velodyne_dir:
                local = os.path.join(args.velodyne_dir, seq, "velodyne", f"{i:06d}.bin")
            if local and os.path.exists(local):
                shutil.copyfile(local, vdst)
            else:
                if velo_zip is None:
                    from remotezip import RemoteZip
                    velo_zip = RemoteZip(args.velodyne_zip_url)
                copy_member(velo_zip, f"dataset/sequences/{seq}/velodyne/{i:06d}.bin", vdst)
        print(f"seq {seq}: {n} poses, window {start}-{end} ({end - start} scans) ready in {root}")


if __name__ == "__main__":
    main()
