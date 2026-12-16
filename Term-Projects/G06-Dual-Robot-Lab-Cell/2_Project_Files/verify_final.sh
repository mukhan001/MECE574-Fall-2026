#!/bin/sh
# Rebuilds the station for each random rack pose and checks every target pose and the full concurrent motion for collisions.
export PYTHONPATH=~/Desktop/RoboDK.app/Contents/Python; PY=${PY:-python3}
for seed in 1 39; do
  $PY -c "from lab_station import build; build($seed)" >/dev/null 2>&1
  echo "== rack seed $seed"; $PY verify.py $seed S1 S2 S3 S3F S2F S3_nocorr 2>/dev/null | grep -v -E "API Command|Updating|^LC|Dongle"
done
