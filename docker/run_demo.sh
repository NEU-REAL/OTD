#!/usr/bin/env bash
# Headless OTD benchmark: runs run_otd_KITTI on the SemanticKITTI windows of the paper
# (Table I) and compares PR / RR / F1 with the paper's numbers.
#
# Environment: DATA_ROOT (default /data, holds sequences/<SEQ>/), SEQS (default "00 01 02 05 07"),
# OUT_DIR (default: a new temporary directory) for the per-sequence logs.
# Pass criterion (fixed before the first run): every sequence's F1 >= paper F1 - 0.02.
set -u
source /opt/ros/noetic/setup.bash
source /home/otd/catkin_ws/devel/setup.bash

DATA_ROOT=${DATA_ROOT:-/data}
SEQS=${SEQS:-"00 01 02 05 07"}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
TOL=${TOL:-0.02}
mkdir -p "$OUT_DIR"
export ROS_LOG_DIR="$OUT_DIR/roslog"

# Paper Table I, "Ours": PR[%] RR[%] F1
declare -A PAPER=(
  [00]="98.819 98.686 0.988" [01]="99.013 95.494 0.972" [02]="98.682 98.954 0.988"
  [05]="97.316 99.520 0.984" [07]="96.490 98.492 0.975")

overall=PASS
summary=""
port=$((11311 + ${ROS_DOMAIN_ID:-0}))
export ROS_MASTER_URI="http://localhost:${port}"
for seq in $SEQS; do
  if [ ! -f "$DATA_ROOT/sequences/$seq/poses.txt" ]; then
    echo "[demo] seq $seq: missing $DATA_ROOT/sequences/$seq (see docker/prepare_semantickitti.py)"
    overall=FAIL; continue
  fi
  log="$OUT_DIR/otd_$seq.log"
  echo "[demo] seq $seq: running OTD (log: $log)"
  start=$(date +%s)
  roslaunch -p "$port" otd otd_kitti_headless.launch seq:="$seq" \
      dataset_path:="$DATA_ROOT/sequences/$seq" > "$log" 2>&1
  secs=$(( $(date +%s) - start ))
  pr=$(sed -n 's/^The PR is \([0-9.]*\).*/\1/p' "$log" | tail -1)
  rr=$(sed -n 's/^The RR is \([0-9.]*\).*/\1/p' "$log" | tail -1)
  f1=$(sed -n 's/^The F1 score is \([0-9.]*\).*/\1/p' "$log" | tail -1)
  t_otd=$(sed -n 's/^The average otd time is \([0-9.]*\).*/\1/p' "$log" | tail -1)
  t_gs=$(sed -n 's/^The average ground segmentation time is \([0-9.]*\).*/\1/p' "$log" | tail -1)
  counts=$(grep -E "^The num of sta and dyn" "$log" | tr '\n' ' ')
  read -r ppr prr pf1 <<< "${PAPER[$seq]}"
  if [ -z "$f1" ]; then
    echo "[demo] seq $seq: no result line; last log lines:"; tail -5 "$log"
    overall=FAIL; verdict=FAIL
  else
    verdict=$(python3 -c "import sys; print('PASS' if float(sys.argv[1]) >= float(sys.argv[2]) - float(sys.argv[3]) else 'FAIL')" "$f1" "$pf1" "$TOL")
    [ "$verdict" = PASS ] || overall=FAIL
  fi
  echo "[demo] seq $seq: $counts"
  line=$(printf "seq %s  ours PR %s RR %s F1 %s | paper PR %s RR %s F1 %s | ground seg %s + otd %s ms/frame, wall %ss | %s" \
    "$seq" "${pr:--}" "${rr:--}" "${f1:--}" "$ppr" "$prr" "$pf1" "${t_gs:--}" "${t_otd:--}" "$secs" "$verdict")
  echo "[demo] $line"
  summary+="$line"$'\n'
done
echo "[demo] ---- summary (criterion: F1 >= paper F1 - $TOL on every sequence) ----"
printf "%s" "$summary"
echo "[demo] RESULT: $overall"
[ "$overall" = PASS ]
