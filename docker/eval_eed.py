#!/usr/bin/env python3
"""Detection rate on one EED sequence (paper Table II, metric of Mitrokhin et al. 2018).

Reads the segmentation images written by MotionSeg::Visualization (<results>/<k>.png, one per
processed time window, label colours ranked by label size, grey = largest label = background)
and the window timestamps (<data>/timestamp.csv, one line per image, the earliest normal-flow
timestamp of the window).  For every ground-truth box of EED boundingbox.txt the image whose
window centre is closest in time is taken, and the convex hull BD of each non-background label
is compared with the GT box BG.  A detection is successful when

    |BD n BG| > 0.5 |BG|   and   |BD n BG| > |BD n not(BG)|

(the hull covers more than half of the GT box and lies more inside it than outside).
Two label choices are reported:
  best  - success if any single non-background label satisfies the criterion (primary);
  union - one hull over all non-background labels together (no label selection).
A looser reading of the same formula is reported for information only (added after the first
run, not used for PASS/FAIL):
  inside - success if any single non-background label has more than half of its hull inside
           the GT box (|BD n BG| > 0.5 |BD|, i.e. only the second condition).
"""
import argparse
import json
import os
import re

import cv2
import numpy as np

# BGR colours of MotionSeg::Visualization, in label-rank order (index 0 = largest label).
COLORS = [(128, 128, 128), (0, 0, 255), (255, 0, 0), (0, 255, 0),
          (255, 0, 255), (0, 165, 255), (255, 255, 0), (128, 0, 128)]
MIN_POINTS = 3


def read_gt(path):
    boxes = []
    pat = re.compile(r"([0-9.]+),\s*x=\s*(-?\d+),\s*y=\s*(-?\d+),\s*w=\s*(\d+),\s*h=\s*(\d+)")
    with open(path, encoding="utf-8") as f:
        for line in f:
            m = pat.search(line)
            if m:
                t, x, y, w, h = m.groups()
                boxes.append((float(t), int(x), int(y), int(w), int(h)))
    return boxes


def hull_mask(points, shape):
    mask = np.zeros(shape, np.uint8)
    if len(points) < MIN_POINTS:
        return None
    hull = cv2.convexHull(points.astype(np.int32))
    cv2.fillConvexPoly(mask, hull, 1)
    return mask.astype(bool)


def detected(hmask, gmask):
    if hmask is None:
        return False, 0.0, 0.0
    inter = np.count_nonzero(hmask & gmask)
    outside = np.count_nonzero(hmask & ~gmask)
    cover = inter / max(1, np.count_nonzero(gmask))
    return (cover > 0.5 and inter > outside), cover, inter / max(1, inter + outside)


def evaluate(results, timestamps, gt_path, interval):
    with open(timestamps, encoding="utf-8") as f:
        ts = [float(v) for v in f.read().split()]
    n_img = len([p for p in os.listdir(results) if re.fullmatch(r"\d+\.png", p)])
    n = min(len(ts), n_img)
    centres = np.array(ts[:n]) + interval / 2.0
    rows = []
    for t, x, y, w, h in read_gt(gt_path):
        k = int(np.argmin(np.abs(centres - t)))
        img = cv2.imread(os.path.join(results, f"{k}.png"))
        gmask = np.zeros(img.shape[:2], bool)
        gmask[max(0, y):y + h, max(0, x):x + w] = True
        best_ok, best_cover, labels, inside_ok = False, 0.0, 0, False
        all_pts = []
        for color in COLORS[1:]:
            ys, xs = np.nonzero(np.all(img == np.array(color, np.uint8), axis=2))
            if len(xs) < MIN_POINTS:
                continue
            labels += 1
            pts = np.stack([xs, ys], axis=1)
            all_pts.append(pts)
            ok, cover, frac_in = detected(hull_mask(pts, gmask.shape), gmask)
            best_ok = best_ok or ok
            inside_ok = inside_ok or frac_in > 0.5
            best_cover = max(best_cover, cover)
        union_ok = False
        if all_pts:
            union_ok, _, _ = detected(hull_mask(np.concatenate(all_pts), gmask.shape), gmask)
        rows.append({"t_gt": t, "frame": k, "dt_ms": 1e3 * (centres[k] - t), "labels": labels,
                     "best": bool(best_ok), "union": bool(union_ok), "inside": bool(inside_ok), "best_cover": best_cover})
    return rows, n


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n", maxsplit=1)[0])
    ap.add_argument("--results", required=True, help="directory with <k>.png")
    ap.add_argument("--timestamps", required=True, help="timestamp.csv written by the node")
    ap.add_argument("--gt", required=True, help="EED boundingbox.txt")
    ap.add_argument("--interval", type=float, required=True, help="window length [s]")
    ap.add_argument("--name", default="")
    ap.add_argument("--json", help="write per-box rows here")
    args = ap.parse_args()
    rows, n = evaluate(args.results, args.timestamps, args.gt, args.interval)
    nb = len(rows)
    best = sum(r["best"] for r in rows)
    union = sum(r["union"] for r in rows)
    inside = sum(r["inside"] for r in rows)
    print(f"[eval] {args.name}: frames={n} gt_boxes={nb} "
          f"best={best}/{nb} ({100.0 * best / max(1, nb):.2f} %) "
          f"union={union}/{nb} ({100.0 * union / max(1, nb):.2f} %) "
          f"inside={inside}/{nb} ({100.0 * inside / max(1, nb):.2f} %) "
          f"max|dt|={max((abs(r['dt_ms']) for r in rows), default=0):.1f} ms")
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump({"name": args.name, "frames": n, "rows": rows,
                       "best_rate": 100.0 * best / max(1, nb),
                       "union_rate": 100.0 * union / max(1, nb),
                       "inside_rate": 100.0 * inside / max(1, nb)}, f, indent=1)


if __name__ == "__main__":
    main()
