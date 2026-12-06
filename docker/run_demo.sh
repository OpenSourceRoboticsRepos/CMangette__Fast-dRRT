#!/bin/bash
# Headless demo: polyshape-shim self-test, Fast-dRRT on the bundled 12-vehicle
# intersection (3 seeds), and the dRRT* baseline (no brute-force connector)
# with a wall-clock limit (BASELINE_TIMEOUT, default 300 s).
REPO=${REPO:-/repo}; export REPO
SEEDS=${SEEDS:-"1 2 3"}
BASELINE_TIMEOUT=${BASELINE_TIMEOUT:-300}
fail=0
octave-cli "$REPO/docker/test_polyshape_shim.m" 2>&1 | grep -v -e shadows -e 'called from' -e test_polyshape || fail=1
pass=0; total=0
for s in $SEEDS; do
  total=$((total+1))
  out=$(PLANNER=fast_dRRT NROBOTS=12 SEED=$s octave-cli "$REPO/docker/run_demo.m" 2>&1)
  echo "$out" | grep '^\[demo\]'
  echo "$out" | grep -q 'RESULT: PASS' && pass=$((pass+1))
done
echo "[demo] Fast-dRRT: $pass/$total seeds solved collision-free"
for n in 4 12; do
  echo "[demo] baseline dRRT_Star, $n vehicles, limit ${BASELINE_TIMEOUT}s"
  out=$(PLANNER=dRRT_Star NROBOTS=$n SEED=1 timeout "$BASELINE_TIMEOUT" octave-cli "$REPO/docker/run_demo.m" 2>&1)
  rc=$?
  echo "$out" | grep -e 'solution found' -e 'RESULT'
  [ $rc -eq 124 ] && echo "[demo] baseline dRRT_Star ($n vehicles): no solution within ${BASELINE_TIMEOUT}s"
done
if [ $fail -eq 0 ] && [ $pass -eq $total ]; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"; exit 1
fi
