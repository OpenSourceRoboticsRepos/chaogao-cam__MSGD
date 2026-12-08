#!/bin/bash
# MSGD replication demo: run MSGD (upstream build) and g2o (Gauss-Newton, CHOLMOD) on
# the shipped datasets, compute the State-Squared (SS) error against the shipped ground
# truth, and compare with the values read from the paper/thesis plots.
set -u
cd /msgd
ITERS=${ITERS:-100}
ODOM_INFO=${ODOM_INFO:-10}
OUT=${OUT:-/out}
DATASETS=${DATASETS:-"WGB2a-1 WGB2a-2 WGB2a-3 WGB2a-4 WGB1-1 WGB1-2 WGB1-3 WGB1-4 WGB1-5 WGB2-1 WGB2-2 WGB2-3 WGB2-4 ENG-1 ENG-2 RUTH-1 RUTH-2 KX-1 KX-2"}
EVAL="python3 docker/msgd_eval.py"
mkdir -p "$OUT"
CSV=$OUT/results.csv
echo "dataset,poses,lc_constraints,minibatches,sse_init,sse_msgd,sse_msgd_rigid,msgd_time_s,msgd_O2_time_s,sse_g2o,g2o_time_s,msgd_paper,g2o_paper" > "$CSV"
ref() { awk -F, -v d="$1" -v c="$2" '$1==d{print $c}' docker/paper_reference.csv; }

printf "%-8s %6s %6s %4s | %8s %8s %8s %8s | %9s %8s | %7s %7s\n" dataset poses LCs MB init msgd t_msgd t_O2 g2o t_g2o p_msgd p_g2o
for d in $DATASETS; do
    in=datasets/$d.g2o; gt=datasets/${d}_groundtruth.g2o
    o=$OUT/$d; mkdir -p "$o"
    log=$(msgd -in "$in" -out "$o" -i "$ITERS" 2>/dev/null)
    poses=$(echo "$log" | awk '/Number of Poses/{print $4}')
    ncst=$(echo "$log" | awk '/Number of Constraints/{print $4}')
    nmb=$(echo "$log" | awk '/Number of Mini-batches/{print $4}')
    tm=$(echo "$log" | awk '/Total Time/{print $4}')
    read sinit _ < <($EVAL sse "$o/initial.g2o" "$gt")
    read smsgd smsgd_r < <($EVAL sse "$o/final.g2o" "$gt")
    mkdir -p "$o/O2"
    tO2=$(msgd_O2 -in "$in" -out "$o/O2" -i "$ITERS" 2>/dev/null | awk '/Total Time/{print $4}')
    # g2o baseline: odometry edges synthesised from the initial PDR poses + loop closures
    $EVAL odom "$in" "$o/g2o_input.g2o" "$ODOM_INFO" > /dev/null
    t0=$(date +%s.%N)
    g2o -v -i "$ITERS" -solver gn_var_cholmod -o "$o/g2o_final.g2o" "$o/g2o_input.g2o" > "$o/g2o.log" 2>&1
    t1=$(date +%s.%N)
    tg=$(awk -v a="$t0" -v b="$t1" 'BEGIN{printf "%.3f", b-a}')
    tg_opt=$(grep -o "time= [0-9.e-]*" "$o/g2o.log" | awk '{s+=$2} END{printf "%.3f", s}')
    if [ -s "$o/g2o_final.g2o" ]; then read sg2o _ < <($EVAL sse "$o/g2o_final.g2o" "$gt"); else sg2o=nan; fi
    pm=$(ref "$d" 2); pg=$(ref "$d" 3)
    printf "%-8s %6s %6s %4s | %8.3f %8.3f %8.3f %8.3f | %9.3f %8s | %7s %7s\n" "$d" "$poses" "$ncst" "$nmb" "$sinit" "$smsgd" "$tm" "$tO2" "$sg2o" "$tg_opt" "$pm" "$pg"
    echo "$d,$poses,$ncst,$nmb,$sinit,$smsgd,$smsgd_r,$tm,$tO2,$sg2o,$tg_opt,$pm,$pg" >> "$CSV"
done
echo
echo "(SS errors in m^2 after best similarity alignment of the ground truth, 100 iterations;"
echo " times in s: msgd = upstream -g build, msgd_O2 = -O2 build, g2o = sum of g2o per-iteration times;"
echo " p_msgd/p_g2o = values read from the thesis plots, Figs. A.9-A.12)"
python3 - "$CSV" <<'PY'
import csv, math, sys
rows = list(csv.DictReader(open(sys.argv[1])))
n = len(rows)
better_g2o = sum(float(r['sse_msgd']) < float(r['sse_g2o']) if r['sse_g2o'] != 'nan' else True for r in rows)
better_init = sum(float(r['sse_msgd']) < float(r['sse_init']) for r in rows)
close = [r for r in rows if r['msgd_paper'] not in ('-', '')]
within = sum(float(r['sse_msgd']) <= 2 * float(r['msgd_paper']) + 0.1 for r in close)
print("[demo] MSGD better than the initial PDR trajectory (informative): %d/%d datasets" % (better_init, n))
print("[demo] MSGD beats g2o (Gauss-Newton): %d/%d datasets" % (better_g2o, n))
print("[demo] MSGD SS error within 2x(+0.1 m^2) of the paper value: %d/%d datasets" % (within, len(close)))
ok = better_g2o >= 0.8 * n and within >= 0.8 * len(close)
print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
PY
