#!/usr/bin/env python3
"""Helpers for the MSGD replication demo.

  msgd_eval.py odom   <input.g2o> <out.g2o> [odom_info]
      Write a g2o graph for a global-pose back-end (g2o): all vertices, odometry
      edges synthesised from consecutive initial (PDR) poses, plus the loop-closure
      edges of the dataset (the shipped datasets contain only loop closures).
  msgd_eval.py sse    <result.g2o> <groundtruth.g2o>
      Print the State-Squared error (mean squared xy distance, Gao 2017 Eq. 5.9)
      after the best similarity transform (as MATLAB procrustes, which reproduces
      the paper's numbers) and after the best rigid transform.
"""
import math
import sys

import numpy as np


def read_vertices(path):
    ids, xy, th = [], [], []
    with open(path) as f:
        for line in f:
            p = line.split()
            if p and p[0] == "VERTEX_SE2":
                ids.append(int(p[1]))
                xy.append((float(p[2]), float(p[3])))
                th.append(float(p[4]) if len(p) > 4 else 0.0)
    return ids, np.array(xy), np.array(th)


def align(A, B, scale=True):
    """Transform B onto A minimising the squared error, like MATLAB procrustes()
    defaults (reflection 'best', scaling on). Returns the SS error."""
    best = None
    for refl in (False, True):
        Bb = B.copy()
        if refl:
            Bb[:, 0] *= -1
        ca, cb = A.mean(0), Bb.mean(0)
        H = (Bb - cb).T @ (A - ca)
        U, S, Vt = np.linalg.svd(H)
        D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
        R = Vt.T @ D @ U.T
        s = (S * np.diag(D)).sum() / np.sum((Bb - cb) ** 2) if scale else 1.0
        Bt = s * (R @ (Bb - cb).T).T + ca
        e = float(np.mean(np.sum((A - Bt) ** 2, axis=1)))
        best = e if best is None else min(best, e)
    return best


def sse(result, gt):
    """Returns (SS error with similarity alignment, SS error with rigid alignment).
    Both allow a reflection: some shipped groundtruth files (ENG, KX) are mirrored
    with respect to the PDR frame of the datasets."""
    ri, rxy, _ = read_vertices(result)
    gi, gxy, _ = read_vertices(gt)
    gmap = dict(zip(gi, range(len(gi))))
    B = gxy[[gmap[i] for i in ri]]
    return align(rxy, B, True), align(rxy, B, False)


def odom(inp, out, info):
    ids, xy, th = read_vertices(inp)
    with open(inp) as f:
        lc = [l for l in f if l.startswith("EDGE_SE2")]
    with open(out, "w") as o:
        for i, (x, y), t in zip(ids, xy, th):
            o.write("VERTEX_SE2 %d %.6f %.6f %.6f\n" % (i, x, y, t))
        o.write("FIX %d\n" % ids[0])
        for k in range(len(ids) - 1):
            dx, dy = xy[k + 1] - xy[k]
            c, s = math.cos(th[k]), math.sin(th[k])
            lx, ly = c * dx + s * dy, -s * dx + c * dy
            dth = math.atan2(math.sin(th[k + 1] - th[k]), math.cos(th[k + 1] - th[k]))
            o.write("EDGE_SE2 %d %d %.6f %.6f %.6f %g 0 0 %g 0 %g\n"
                    % (ids[k], ids[k + 1], lx, ly, dth, info, info, info))
        o.writelines(lc)
    print("odometry edges: %d, loop-closure edges: %d" % (len(ids) - 1, len(lc)))


if __name__ == "__main__":
    if sys.argv[1] == "sse":
        print("%.4f %.4f" % sse(sys.argv[2], sys.argv[3]))
    elif sys.argv[1] == "odom":
        odom(sys.argv[2], sys.argv[3], float(sys.argv[4]) if len(sys.argv) > 4 else 10.0)
    else:
        sys.exit(__doc__)
