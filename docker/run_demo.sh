#!/bin/bash
# Headless demo: C++ synthetic benchmark of upstream QuEst.cpp, then the authors'
# MATLAB toolbox in GNU Octave on the same problems.
TRIALS=${1:-1000}
CSV=/tmp/quest_trials.csv
echo "[demo] upstream ROS node binary: $(ls -la /opt/quest/bin/quest_ros_node | awk '{print $5" bytes"}') (built, not launched)"
/opt/quest/bin/quest_harness "$TRIALS" "$CSV"; H=$?
echo
if [ -d /opt/quest/matlab ]; then
  octave-cli --no-gui --norc /opt/quest/docker/compare_matlab.m "$CSV" /opt/quest/matlab; O=$?
else
  echo "[demo] MATLAB toolbox not present, skipping comparison"; O=0
fi
echo
if [ $H -eq 0 ] && [ $O -eq 0 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL (harness=$H octave=$O)"; exit 1; fi
