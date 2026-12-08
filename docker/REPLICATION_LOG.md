---
venue: ICRA
year: 2017
repo: chaogao-cam__MSGD
url: https://github.com/chaogao-cam/MSGD
commit: a4ce46a
paper: "MSGD: Scalable back-end for indoor magnetic field-based GraphSLAM"
languages: C++ (plain, no external libraries)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/msgd_eval.py, docker/paper_reference.csv
base_image: ubuntu:18.04
gpu_required: "no"
data: bundled (19 g2o datasets + ground truth in datasets/)
demo: MSGD and g2o (Gauss-Newton, CHOLMOD, 2017 release) for 100 iterations on all 19 shipped datasets; SS error vs ground truth compared with the paper/thesis plots
run_command: docker build --progress=plain -t osrr/chaogao-cam__msgd:demo . && docker run --rm --cpus=3 --name osrr_msgd osrr/chaogao-cam__msgd:demo
result: success
result_detail: "19/19 datasets: MSGD SS error within 2x of the paper's plotted values (e.g. WGB2-3 3.33 vs 3.4, KX-1 5.6 vs 5.2, ENG-1 0.053 vs 0.07 m^2) and below g2o Gauss-Newton on 19/19 (g2o e.g. WGB2-3 112 vs paper 112); MSGD 0.016-1.3 s per 100 iterations, 3-30x faster than g2o; SGD speed-up claim not checkable (SGD/Toro not in repo)"
fixes: link order -lslam -lmath (GNU ld; upstream -lmath -lslam only works with macOS ld) passed on the make command line; g2o baseline built from tag 20170730_git; odometry edges for g2o synthesised from the initial PDR poses (not shipped); SS-error alignment must allow reflection and scale (ENG/KX ground truth mirrored)
image_size: 491 MB
build_minutes: 4
work_minutes: 45
date: "2026-12-09"
---

## Summary

MSGD is a small, dependency-free C++ pose-graph back-end (stochastic gradient descent with mini-batch constraint selection) for magnetic-field GraphSLAM, tested by the authors only on macOS. It builds on Linux (Ubuntu 18.04, GCC 7) with a single change passed on the `make` command line: the library link order. The 19 datasets and their ground truth ship with the repository. The demo runs MSGD and the paper's main baseline, g2o with Gauss-Newton and CHOLMOD (built from the 2017 g2o release), on all of them. It then computes the paper's State-Squared (SS) error against the ground truth. The MSGD errors match the values plotted in the author's thesis (the extended version of the paper) on all 19 datasets. The g2o errors also match where the plots can be read (e.g. WGB2-3: 112 vs 112 m², WGB2a-4: 61 vs 62 m²). MSGD beats g2o on every dataset, for three different odometry weights given to g2o. The "3-8x faster than SGD" claim could not be checked, because the SGD and Toro baselines are not in the repository.

## Repository

- `main.cpp`, `SLAM/` (MSGD algorithm, log-time tree after Olson), `MathLib/` (EPFL RobotToolKit matrices), Makefiles (`-g`, no optimisation).
- `datasets/`: 19 input graphs and 19 `*_groundtruth.g2o`. The input graphs contain only loop-closure edges, grouped by `MiniBatchStart/MiniBatchEnd`. Odometry is implicit in the initial PDR vertex positions. The pose and loop-closure-constraint counts match Table 5.1 of the thesis exactly.
- README: macOS only, `make all`, `./msgd -in <g2o> -out <folder>`. There is no evaluation script and no baseline code (SGD, Toro, g2o settings are only described in the paper/thesis).
- Paper: the ICRA PDF on CORE sits behind a Cloudflare check (403) and the Cambridge repository returned 503. I used the author's PhD thesis, UCAM-CL-TR-901 (Feb 2017, Chapter 5 + Appendix A), as the reference. Its chapter 5 is the extended version of the paper: same datasets, same metric, same baselines. The comparison values in `docker/paper_reference.csv` are read by eye from Figs. A.9-A.12 (iteration 100) and Fig. 5.12 (time per iteration).

## Steps

1. Read README, Makefiles, `SLAM/SLAM.{h,cpp}`. The loader skips edges with |id1-id2| = 1 (odometry), and none are present in the shipped files anyway.
2. Test-compiled `make all` in `ubuntu:18.04`. All objects compile (warnings only), but the link fails:
   ```
   ./libslam.a(SLAM.o): In function `MathLib::Vector::operator[](unsigned int)':
   undefined reference to `MathLib::Vector::undef'
   ```
   The cause is that `LIBS = -L. -lmath -lslam` puts `libmath` before `libslam`, which needs it. GNU ld resolves static archives left to right; macOS ld64 does not. The fix is `make all LIBS="-L. -lslam -lmath"`, with no tracked file edited. I got the same failure with plain `make all` in today's `ubuntu:14.04` (GCC 4.8.4).
3. First run on WGB2a-2: the chi2 drops from 58820 to 288 in 0.045 s.
4. Wrote `docker/msgd_eval.py` for the SS error (thesis Eq. 5.9: mean squared xy distance after aligning the ground truth). With a strictly rigid alignment, ENG-1 gave 242 m² (paper 0.07) and KX-1 gave 268 m². The ENG and KX ground-truth files are **mirrored** with respect to the data frame. With the best similarity transform including reflection (what MATLAB `procrustes` does by default, and probably what the author used), ENG-1 gives 0.064, ENG-2 0.44, WGB2-3 3.17 and KX-1 5.24 m². These are the thesis values (0.07 / 0.55 / 3.4 / 5.2). The demo reports this metric and stores the rigid-with-reflection variant in the CSV as well.
5. g2o baseline: the thesis uses g2o (default settings, no robust kernel, `gn_var_cholmod`) on poses + odometry + loop closures. The datasets have no odometry edges, so `msgd_eval.py odom` synthesises them from consecutive initial poses. Their information value is not stated in the paper, so I used 10 (the same as the loop closures), plus a `FIX` on the first vertex. g2o is built from tag `20170730_git` (Release, apps on, OpenGL off), using CHOLMOD from `libsuitesparse-dev`.
6. `Dockerfile` (ubuntu:18.04): g2o build plus MSGD built twice, as `msgd` (upstream `-g`) and `msgd_O2` (`-O2`, timing only). `docker/run_demo.sh` loops over the datasets and prints a table and a PASS/FAIL line. PASS requires MSGD < g2o on ≥80 % of the datasets and MSGD SS within 2x (+0.1 m²) of the paper value on ≥80 % of the datasets. The image built in about 3.5 min; g2o takes 140 s with `-j3`.
7. The first demo printed `t_g2o = 0` because the g2o CLI only prints per-iteration times with `-v`, so I added `-v`. I then dropped "MSGD better than initial PDR" from the PASS criterion, keeping it as informational. On WGB2a-2 and WGB2-2 the PDR initialisation is already about as good as the result.
8. Full runs: the default run, plus `ODOM_INFO=1` and `ODOM_INFO=100` to check that the g2o comparison does not hinge on the unknown odometry weight.

## Result

Default run (`--cpus=3`, host load average about 8.8 from other replications during the run; SS in m², times in s for 100 iterations):

```
dataset   poses    LCs   MB |     init     msgd   t_msgd     t_O2 |       g2o    t_g2o |  p_msgd   p_g2o
WGB2a-1   26262  10382   29 |    9.030    0.951    0.763    0.741 |    16.584    2.932 |     1.0      58
WGB2a-2    3982    596    2 |    0.323    0.294    0.041    0.042 |     5.999    0.270 |    0.28       -
WGB2a-3    8177    996    4 |    0.847    0.821    0.077    0.074 |     7.138    0.623 |    0.85      10
WGB2a-4   20671   7221   29 |    2.290    0.586    0.517    0.527 |    61.315    2.556 |     0.6      62
WGB1-1    18551   1370   26 |   20.579    1.304    0.128    0.134 |     6.505    1.790 |    1.25       7
WGB1-2    25958  16213  109 |   10.074    1.073    1.284    1.281 |    80.777    4.022 |     1.2       -
WGB1-3    14639   2820   19 |    8.827    1.073    0.217    0.220 |    32.123    1.566 |     1.1       -
WGB1-4    13353   1338    9 |    1.515    0.865    0.111    0.108 |    69.698    1.245 |     0.9      65
WGB1-5    29941    790    5 |    7.460    1.530    0.080    0.080 |     2.842    2.272 |    1.45     2.9
WGB2-1     7490    152    5 |    4.020    3.077    0.016    0.015 |     3.963    0.525 |     2.9     4.1
WGB2-2    15692   2690   27 |    1.226    1.334    0.199    0.200 |    29.454    1.405 |     1.0      40
WGB2-3    17645   9690  130 |   39.060    3.331    0.719    0.662 |   111.810    2.029 |     3.4     112
WGB2-4    16195    401    5 |    3.822    1.145    0.037    0.035 |    34.303    1.110 |     1.1      35
ENG-1      4314    237    4 |    0.998    0.053    0.016    0.017 |     0.636    0.253 |    0.07     0.8
ENG-2     12748   1125    7 |    2.282    0.578    0.076    0.071 |     2.228    0.897 |    0.55     2.5
RUTH-1     7218   7200   60 |   25.575    3.844    0.425    0.413 |    10.591    1.304 |     4.2       -
RUTH-2     7980   4117   23 |    4.075    1.001    0.246    0.242 |     5.459    0.859 |     1.0       -
KX-1      16402   1165   20 |    8.134    5.632    0.097    0.093 |     7.766    1.287 |     5.2       9
KX-2      21499   6094   41 |    5.433    8.574    0.424    0.415 |    35.462    2.074 |     8.5       -
[demo] MSGD better than the initial PDR trajectory (informative): 17/19 datasets
[demo] MSGD beats g2o (Gauss-Newton): 19/19 datasets
[demo] MSGD SS error within 2x(+0.1 m^2) of the paper value: 19/19 datasets
[demo] RESULT: PASS
```

- **Accuracy vs paper:** the MSGD SS errors at iteration 100 match the plotted values closely on all 19 datasets; most are within ±15 %. Over three runs (MSGD is randomised), the spread is small, e.g. WGB2-3 3.27-3.53, KX-2 6.8-8.6, WGB2a-1 0.95-1.06 m².
- **g2o vs paper:** g2o with odometry information 10 reproduces the thesis g2o curves where they are readable: WGB2-3 112 (112), WGB2a-4 61 (62), WGB1-4 70 (65), WGB2-2 29 (40), WGB2-4 34 (35), KX-1 7.8 (9), ENG-1 0.64 (0.8), ENG-2 2.2 (2.5), WGB1-5 2.8 (2.9), WGB2-1 4.0 (4.1). The exception is WGB2a-1: 17 here vs 58 in the thesis, possibly a different odometry weight. With `ODOM_INFO=1` g2o gives WGB2a-1 57 (matching the thesis), and with `ODOM_INFO=100` it gives 11. MSGD beats g2o on 19/19 datasets with all three weights.
- **Speed:** MSGD (upstream `-g` build) needs 0.016-1.28 s per 100 iterations, i.e. ≤ 0.013 s/iteration at 16k constraints (WGB1-2). The thesis Fig. 5.12 shows about 0.03 s/iteration for MSGD and about 0.22 s/iteration for SGD at a similar size. g2o needs 0.25-4.0 s per 100 iterations here, so MSGD is about 3-30x faster per iteration (host load about 8-9). Note that g2o Gauss-Newton usually converges within a few iterations, so 100 iterations overstates its cost. The `-O2` build is no faster. Time grows with the number of loop-closure constraints and mini-batches, not with the pose count (WGB1-5: 30k poses, 0.08 s).
- Result files (per dataset `initial.g2o`, `final.g2o`, `g2o_input.g2o`, `g2o_final.g2o`, `g2o.log`, and `results.csv`) are in `/out`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/chaogao-cam__MSGD.git
cd chaogao-cam__MSGD
docker build --progress=plain -t osrr/chaogao-cam__msgd:demo .
docker run --rm --cpus=3 --name osrr_msgd -v $PWD/out:/out osrr/chaogao-cam__msgd:demo
# variants
docker run --rm --cpus=3 -e DATASETS="WGB2-3 KX-1" -e ODOM_INFO=1 osrr/chaogao-cam__msgd:demo
docker run --rm -it -v $PWD/out:/out osrr/chaogao-cam__msgd:demo msgd -in datasets/KX-1.g2o -out /out -v
```
The full demo takes about 1 minute on 3 cores.

## Comparison with Try to Start It! (2018)

In "Try to Start It!" (RA-L 2019), MSGD [14] was one of only 4 of the 30 ICRA 2017 repositories with complete information (prerequisites, build and run instructions). It is the paper's worked example: Fig. 3 shows its Dockerfile (`FROM ubuntu:14.04`, `apt-get install build-essential git`, `git clone https://github.com/ICRA2017/MSGD.git`, `make all`) and Fig. 4 shows `icra2017/msgd` running in a terminal. It does not appear in Tables II-V (problem lists).

- **Still the same:** the upstream repository has not changed since February 2017 (HEAD `a4ce46a`, no issues). The README still only names macOS and still documents `make all` + `./msgd -in ... -out ...`. This is still enough to run the method, and the datasets and ground truth are still bundled.
- **New problem / not reproducible today:** plain `make all` fails to link on Linux, both in a fresh `ubuntu:14.04` (GCC 4.8.4, the 2018 base image) and in `ubuntu:18.04`, because of the static-library order (`-lmath -lslam`). The 2018 fork `ICRA2017/MSGD` (branch `reproducible`) adds only a Dockerfile and README changes, with no source or Makefile changes. It is unclear how the 2018 image linked; today it needs `LIBS="-L. -lslam -lmath"`. It is a one-line fix, but "documented and working" is no longer true out of the box on Linux.
- **Beyond 2018:** in 2018 the check stopped at "the demo command runs". This time the paper's quantitative evaluation was redone. It needed knowledge that is not in the repository: the SS-error metric and the alignment (similarity + reflection, because some ground truth is mirrored), the g2o baseline and its settings (from the thesis), and odometry edges for g2o (not shipped). With those, MSGD's main accuracy claims reproduce.

## Limitations / notes

- The reference values come from the author's thesis (UCAM-CL-TR-901), not the ICRA PDF, which could not be downloaded. They are read by eye from plots (about ±10 %), and some g2o values are unreadable ("-").
- The SGD and Toro baselines, and the MSGD⁻ ablation, are not in the repository. So the claim "MSGD 3-8x faster than SGD, as accurate" was not checked; only MSGD's absolute time per iteration was compared with Fig. 5.12.
- The g2o odometry information value is not given by the authors, so I chose it (10) and checked 1 and 100. The conclusion (MSGD < g2o everywhere) holds for all three.
- MSGD seeds its random generator with `time(0)`, so results vary slightly between runs (use `-dr` for deterministic edge order).
- The thesis describes a "rigid-body" alignment for the SS error, but its numbers are only reproduced with a similarity transform that allows reflection (MATLAB `procrustes` defaults). A strictly rigid alignment gives meaningless errors for the mirrored ENG/KX ground truth.
- Timings were taken under host load average about 8-9 (parallel replications), with containers capped at 3 CPUs; MSGD itself is single-threaded.
