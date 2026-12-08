# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What it is

MSGD (Gao & Harle, ICRA 2017, "MSGD: Scalable back-end for indoor magnetic field-based GraphSLAM"):
a 2D pose-graph SLAM back-end based on stochastic gradient descent (Olson-style incremental pose
parameterisation) tuned for magnetic-field loop closures. Loop closures come in *mini-batches*
(one magnetic sequence match = a group of constraints); in each iteration MSGD solves only a few
selected constraints per mini-batch and spreads the error over all poses between the two ends
through a log-time tree (`SLAM/LogTree.h`). Plain C++ (no external libraries), GPLv3.

## Build

```
make all LIBS="-L. -lslam -lmath"    # Linux: the upstream link order (-lmath -lslam) fails with GNU ld
```
Upstream only states macOS (El Capitan / Sierra) support; `Makefile.inc` builds with `-g` and no
optimisation. Output: `./msgd`, plus `libmath.a`, `libslam.a`.

## Run

```
./msgd -in datasets/<name>.g2o -out <existing folder> [-i 100] [-v] [-dr] [-ic] [-sa]
```
Writes `<folder>/initial.g2o` and `<folder>/final.g2o` (VERTEX_SE2 + loop-closure EDGE_SE2), prints
the chi2 before/after and the optimisation wall time. `-dr` disables edge randomisation (otherwise
seeded with `time(0)`, so results vary slightly from run to run).

## Data

`datasets/` holds 19 smartphone magnetic-survey graphs (WGB2a-1..4 with Bat ultrasonic ground
truth; WGB1-*, WGB2-*, ENG-*, RUTH-*, KX-* with manually labelled ground truth) and matching
`*_groundtruth.g2o` (same vertex ids; `VERTEX_SE2 id x y 0 <step>`). The input graphs contain only
loop-closure edges between `MiniBatchStart`/`MiniBatchEnd` markers; odometry is implicit in the
initial (PDR) vertex positions. Some ground-truth files (ENG, KX) are mirrored with respect to the
data frame, so alignment for evaluation must allow a reflection.

## Architecture

- `main.cpp` - argument parsing, `SLAM::loadData()` then `SLAM::optimise()`.
- `SLAM/SLAM.h|cpp` - loader/saver (g2o format), iteration loop, constraint selection
  (`findMaxErrConstraint` per mini-batch), learning rate.
- `SLAM/LogTree.*` - tree for O(log n) incremental-pose updates (based on Olson's Java code).
- `SLAM/Constraint*`, `MiniBatch*`, `Poses*`, `SLAMParas*` - data containers.
- `MathLib/` - vector/matrix classes from EPFL RobotToolKit.

## Docker (replication)

`Dockerfile` (ubuntu:18.04) builds MSGD (upstream `-g` build as `msgd`, a `-O2` build as `msgd_O2`)
and g2o `20170730_git` (CLI `g2o`, solver `gn_var_cholmod`, the baseline used in the paper).

```
docker build --progress=plain -t osrr/chaogao-cam__msgd:demo .
docker run --rm --cpus=3 --name osrr_msgd [-v $PWD/out:/out] osrr/chaogao-cam__msgd:demo
```
`docker/run_demo.sh` runs MSGD and g2o (100 iterations) on all 19 datasets, computes the
State-Squared (SS) error against the ground truth (`docker/msgd_eval.py sse`: mean squared xy error
after the best similarity transform incl. reflection, as MATLAB `procrustes`), compares with
values read from the thesis plots (`docker/paper_reference.csv`) and prints `[demo] RESULT: PASS|FAIL`.
For g2o, odometry edges are synthesised from consecutive initial poses (`msgd_eval.py odom`,
information `ODOM_INFO`, default 10). Env: `DATASETS`, `ITERS`, `ODOM_INFO`, `OUT`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/chaogao-cam__msgd:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/chaogao-cam__msgd:demo osrr/chaogao-cam__msgd:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
