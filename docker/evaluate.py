#!/usr/bin/env python3
"""Compare the dynamic points found by DDLO with the DOALS annotations.

usage: evaluate.py <out_dir> [<indices.csv>]
IoU, precision and recall are computed per scan on the points within 25 m of the sensor and
averaged over the scans. A 0/0 (nothing annotated or nothing found) is left out of the mean;
the values ending in _empty_as_0 count it as 0, which the shape of the paper's Fig. 5 suggests
(its precision falls at high thresholds although IoU and recall are equal). The predicted
indices are the files the authors' code writes with odomNode/evaluation/evaluate. Without
indices.csv only the trajectory error is computed.
"""
import json
import pathlib
import sys

import numpy as np

POINTS = 64 * 2048


def trajectory_error(truth, estimate):
    """RMSE [m] of the positions after a rigid alignment, and the path length."""
    keep = np.isfinite(truth[:, 0]) & np.isfinite(estimate[:, 0])
    ref, est = truth[keep, :3], estimate[keep, :3]
    ref0, est0 = ref - ref.mean(0), est - est.mean(0)
    u, _, vt = np.linalg.svd(est0.T @ ref0)
    sign = np.diag([1, 1, np.sign(np.linalg.det(u @ vt))])
    error = np.linalg.norm(est0 @ (u @ sign @ vt) - ref0, axis=1)
    length = np.linalg.norm(np.diff(ref, axis=0), axis=1).sum()
    return float(np.sqrt((error ** 2).mean())), float(length), int(keep.sum())


def read_annotations(path, order):
    """Return {stamp [ns]: indices in the order the node received the points}."""
    position = np.empty_like(order)
    position[order] = np.arange(order.size)
    result = {}
    with open(path, encoding="ascii") as lines:
        for line in lines:
            values = np.array([v for v in line.strip().split(",") if v], dtype=np.int64)
            if values.size:
                result[int(values[0])] = position[values[1:]]
    return result


def main():
    """Print and store the metrics of one run."""
    out = pathlib.Path(sys.argv[1])
    data = np.load(out / "scans.npz")
    rmse, length, poses = trajectory_error(data["truth"], data["estimate"])
    result = {"scans": len(data["stamps"]), "poses": poses, "ate_rmse_m": rmse, "path_m": length}
    if len(sys.argv) > 2:
        annotations = read_annotations(sys.argv[2], data["order"])
        folder = next((out / "ddlo_eval").iterdir())
        rows, counts = [], np.zeros(3)
        for number, stamp in enumerate(data["stamps"].tolist()):
            path = folder / f"{number + 1:04d}.txt"     # rospy numbers the scans from 1
            if number < 2 or stamp not in annotations:
                continue
            near = np.unpackbits(data["near"][number]).astype(bool)
            found, real = np.zeros(POINTS, bool), np.zeros(POINTS, bool)
            found[np.array(path.read_text().split(), dtype=np.int64)] = True
            real[annotations[stamp]] = True
            found &= near
            real &= near
            hit = np.count_nonzero(found & real)
            sizes = np.array([hit, found.sum(), real.sum()], float)
            counts += sizes
            union = sizes[1] + sizes[2] - hit
            rows.append([hit / union if union else np.nan,
                         hit / sizes[1] if sizes[1] else np.nan,
                         hit / sizes[2] if sizes[2] else np.nan])
        rows = np.array(rows)
        np.savetxt(out / "per_scan.csv", rows, delimiter=",", header="iou,precision,recall")
        mean = np.nanmean(rows, axis=0)
        result.update(annotated_scans=len(rows), iou=mean[0], precision=mean[1], recall=mean[2],
                      scans_without_detection=int(np.isnan(rows[:, 1]).sum()),
                      pooled_iou=counts[0] / (counts[1] + counts[2] - counts[0]),
                      pooled_precision=counts[0] / counts[1], pooled_recall=counts[0] / counts[2])
        for name, value in zip(("iou", "precision", "recall"), np.nan_to_num(rows).mean(axis=0)):
            result[name + "_empty_as_0"] = float(value)
    (out / "result.json").write_text(json.dumps(result, indent=1))
    print("[eval] " + ", ".join(f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}"
                                for k, v in result.items()))


if __name__ == "__main__":
    main()
