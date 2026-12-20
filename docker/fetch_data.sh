#!/bin/bash
# Download the demo data into $1 (default /data):
#  - the authors' EED normal-flow files (Google Drive folder linked in README.md), 190 MB:
#      <dir>/EED/<seq>/{events,flow_xy,undistorted_normalized_xy}.txt
#  - the EED ground-truth boxes (Mitrokhin et al., IROS 2018), 62 MB zip:
#      <dir>/IROS_Dataset/...
# Needs gdown (installed in the image).
set -euo pipefail
DIR=${1:-/data}
mkdir -p "$DIR"
cd "$DIR"
while read -r id path; do
    [ -s "$path" ] && continue
    mkdir -p "$(dirname "$path")"
    for try in 1 2 3; do
        gdown -q --no-cookies -O "$path" "$id" && break
        echo "[fetch] retry $try for $path"; rm -f "$path"; sleep 5
    done
    [ -s "$path" ] || { echo "[fetch] could not download $path"; exit 1; }
done <<'LIST'
1VXtRXF-_KJCyM_s7kwMtczOCWT-mVilH EED/fast_drone/events.txt
1kQIKORjA6P9W4yr3KsbVl3kplM1z9-ny EED/fast_drone/flow_xy.txt
1ovyfrSdWsIcuRUzUIJfHYF8MaAbV8g1S EED/fast_drone/undistorted_normalized_xy.txt
1wWhIgUiDA-zF8cQrA4hYOTk5iGef2vJR EED/light_variations/events.txt
1tKrOoq-7t_MdvecDW0McLWFwPgc6yFI0 EED/light_variations/flow_xy.txt
1vZHoE7n4eYcW8oq4v7Izpw1bUCFR8gaw EED/light_variations/undistorted_normalized_xy.txt
1oCR7WoMBcIAVmk7JMEfpj64F31nk8VWe EED/occlusions/events.txt
1zdfKZRuygJ0wR1H_JEJyf81mOcxpV3-L EED/occlusions/flow_xy.txt
1KayMEAWeURSm_7uhvAQN7exAu_cBXU5G EED/occlusions/undistorted_normalized_xy.txt
1sqmP3xPSVp__RTSLWKSELk3LWGnV6i2Y EED/what_is_background/events.txt
10yz8mjItuwrJ1WX_3JVFUx5dinO90fha EED/what_is_background/flow_xy.txt
14pdwVW5WwaK3yD0nk6_NDjDaj0VOKTo5 EED/what_is_background/undistorted_normalized_xy.txt
LIST
if [ ! -s IROS_Dataset/light_variations/strobe/boundingbox.txt ]; then
    ZIP=$(mktemp --suffix=.zip)
    curl -fsSL -o "$ZIP" https://obj.umiacs.umd.edu/dvs-independent/IROS_Dataset-2018-independent-motion.zip
    unzip -q -o "$ZIP" '*/boundingbox.txt'
    rm -f "$ZIP"
fi
echo "[fetch] data ready in $DIR"
