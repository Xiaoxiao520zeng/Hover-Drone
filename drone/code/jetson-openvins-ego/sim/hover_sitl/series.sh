#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
if (( $# == 0 )); then set -- 23 71; fi
mkdir -p ../../output/hover_sitl
batch="$(mktemp -d "$PWD/../../output/hover_sitl/series-XXXXXX")"
echo "$batch"
dirs=()
failed=0
for seed in "$@"; do
  [[ "$seed" =~ ^[0-9]+$ ]] || exit 2
  for choice in ideal noise rate79 noise79 batch2_nobias batch2 batch5; do
    echo "start $choice $seed"
    if PROFILE="$choice" SEED="$seed" bash run.sh wall >"$batch/console-$choice-$seed.txt" 2>&1; then
      dir=$(head -1 "$batch/console-$choice-$seed.txt")
      python3 -sB report.py "$dir" > /dev/null
      dirs+=("$dir")
      echo "complete $dir"
    else
      ret=$?
      failed=1
      echo "incomplete $ret";tail -6 "$batch/console-$choice-$seed.txt"
      if ((ret>=128)); then exit "$ret"; fi
    fi
  done
done
# 任一轮中断或失败都保留原始记录，避免只汇总成功轮次。
(( failed == 0 )) || exit 1
scripts="$PWD"
cd "$batch"
python3 -sB "$scripts/audit.py" "${dirs[@]}"
python3 -sB "$scripts/table.py"
python3 -sB "$scripts/dashboard.py"
