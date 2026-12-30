#!/bin/bash
# Render mau.html to PNG files, 1280 x 720, with Edge.
cd "$(dirname "$0")"; U="file:///$(pwd -W)/mau.html"
E="/c/Program Files (x86)/Microsoft/Edge/Application/msedge.exe"
while read -r p f; do
  "$E" --headless=new --disable-gpu --hide-scrollbars --force-device-scale-factor=1 --window-size=1280,720 \
    --virtual-time-budget=3000 --user-data-dir="${TMPDIR:-/tmp}/edge-mau" --screenshot="$(pwd -W)/$f.png" "${U// /%20}?p=$p" </dev/null >/dev/null 2>&1
done <<L
auto-ready 1-auto-san-sang
auto-run 2-auto-dang-do
auto-ng 3-auto-NG
auto-home 4-auto-chua-ve-goc
jog 5-manual-jog
teach 6-manual-teach
L
ls -l *.png
