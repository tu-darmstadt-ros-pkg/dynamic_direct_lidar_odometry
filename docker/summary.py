#!/usr/bin/env python3
"""Print IoU, precision and recall of all runs beside the values of the paper.

usage: summary.py <out_dir>
There is no PASS or FAIL: the exit code only says if every scan was processed.
"""
import json
import pathlib
import sys

METRICS = ("iou", "precision", "recall")
PAPER = {"0.3": "0.48 / 0.78 / 0.49 (Sec. IV-C)"}
HEADER = "[demo] {:<22} {:<23} {:<23} {}"

COMPLETE = True
print("[demo] IoU / precision / recall of the dynamic points within 25 m, mean over the scans")
print(HEADER.format("order, threshold", "empty scans left out", "empty scans as 0", "paper"))
for path in sorted(pathlib.Path(sys.argv[1]).glob("*_theta_*/result.json")):
    result = json.loads(path.read_text(encoding="ascii"))
    layout, threshold = path.parent.name.split("_theta_")
    left_out = " / ".join(f"{result[m]:.3f}" for m in METRICS)
    as_zero = " / ".join(f"{result[m + '_empty_as_0']:.3f}" for m in METRICS)
    print(HEADER.format(f"{layout}, {threshold}", left_out, as_zero, PAPER.get(threshold, "see Fig. 5")))
    print(f"[demo]   {result['poses']} poses for {result['scans']} scans (the node uses the first two to "
          f"initialise), trajectory error {result['ate_rmse_m']:.3f} m over {result['path_m']:.0f} m")
    COMPLETE &= result["poses"] == result["scans"] - 2 == result["annotated_scans"]
print("[demo] all scans processed: " + ("yes" if COMPLETE else "NO"))
sys.exit(0 if COMPLETE else 1)
