#!/bin/bash
# Make a copy of upstream QuEst.cpp without the four unconditional debug prints
# (C and N matrices printed on every FindTrans call, best_model / trialcount in RANSAC).
# Numerics are untouched; the upstream file itself is not modified.
set -e
sed -E '/^cout<<"(C|N|best_model|total trialcount): "/d' "$1" > "$2"
echo "[strip_debug] removed $(( $(wc -l < "$1") - $(wc -l < "$2") )) debug lines"
