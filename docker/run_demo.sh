#!/bin/bash
# Headless EED demo (paper Table II): run motion_segmentation on each EED sequence with the
# per-sequence parameters noted in cfg/EED.yaml, then score the detection rate.
set -uo pipefail

DATA_DIR=${DATA_DIR:-/data}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
SEQS=${SEQS:-"fast_drone light_variations occlusions what_is_background"}
PASS_MEAN=${PASS_MEAN:-88.75}
SEQ_TIMEOUT=${SEQ_TIMEOUT:-900}
HERE=$(dirname "$(readlink -f "$0")")
mkdir -p "$OUT_DIR/ros_home"
export ROS_HOME=${ROS_HOME:-$OUT_DIR/ros_home}

if [ ! -s "$DATA_DIR/EED/what_is_background/flow_xy.txt" ] || [ ! -s "$DATA_DIR/IROS_Dataset/light_variations/strobe/boundingbox.txt" ]; then
    "$HERE/fetch_data.sh" "$DATA_DIR" || { echo "[demo] RESULT: FAIL (data download failed)"; exit 1; }
fi

# Per-sequence parameters: the commented blocks of cfg/EED.yaml (interval smooth_term label_term)
# and the GT file of the EED zip.
declare -A PARAMS=(
    [fast_drone]="0.015 6000 60000"
    [light_variations]="0.02 1300 12000"
    [occlusions]="0.01 6500 60000"
    [what_is_background]="0.01 22000 400000"
)
declare -A GT=(
    [fast_drone]=fast_drone
    [light_variations]=light_variations/strobe
    [occlusions]=occlusions
    [what_is_background]=what_is_background
)

roscore -p 11311 > "$OUT_DIR/roscore.log" 2>&1 &
ROSCORE_PID=$!
for _ in $(seq 1 30); do rosnode list > /dev/null 2>&1 && break; sleep 1; done

rates=()
inside=()
status=0
for seq in $SEQS; do
    read -r interval smooth label <<< "${PARAMS[$seq]}"
    work="$OUT_DIR/$seq"
    mkdir -p "$work/results" "$work/results_next"
    for f in events.txt flow_xy.txt undistorted_normalized_xy.txt; do
        ln -sf "$DATA_DIR/EED/$seq/$f" "$work/$f"
    done
    log="$OUT_DIR/$seq.log"
    echo "[demo] $seq: interval=$interval smooth_term=$smooth label_term=$label"
    start=$(date +%s)
    rosrun motion_segmentation motion_segmentation __name:="ms_$seq" \
        _data_file_path:="$work/" _interval:="$interval" _width:=240 _height:=180 \
        _downsample_rate:=2 _fx:=250 _fy:=250 _data_term:=1 \
        _smooth_term:="$smooth" _label_term:="$label" > "$log" 2>&1 &
    pid=$!
    # The node never exits by itself (ros::spin): it is done when the generation thread
    # printed "finish" and every queued window (nodes size >= 5) has been written as a PNG.
    while kill -0 "$pid" 2> /dev/null; do
        if grep -qx 'finish' "$log"; then
            # (the two node threads share stdout, so lines can interleave: match anywhere)
            queued=$(grep -oE 'nodes size: [0-9]+' "$log" | awk '$3 >= 5' | wc -l)
            done_n=$(find "$work/results" -name '*.png' | wc -l)
            if [ "$done_n" -ge "$queued" ]; then
                # and no new image for 3 s
                sleep 3
                [ "$(find "$work/results" -name '*.png' | wc -l)" -eq "$done_n" ] && break
            fi
        fi
        if [ $(( $(date +%s) - start )) -gt "$SEQ_TIMEOUT" ]; then
            echo "[demo] $seq: timeout after ${SEQ_TIMEOUT}s"; status=1; break
        fi
        sleep 1
    done
    if ! kill -0 "$pid" 2> /dev/null; then
        wait "$pid"; rc=$?
        echo "[demo] $seq: node exited early with code $rc (see $log)"; status=1
    else
        kill -INT "$pid"; sleep 2; kill -9 "$pid" 2> /dev/null; wait "$pid" 2> /dev/null
    fi
    awk '/total time:/ {s += $(NF-1); n++} END {if (n) printf "[demo] %s: %d windows segmented, mean segmentation time %.2f ms (paper Table IV, EVIMO: 21.98 ms)\n", seq, n, s/n}' \
        seq="$seq" "$log"
    python3 "$HERE/eval_eed.py" --name "$seq" --results "$work/results" \
        --timestamps "$work/timestamp.csv" --gt "$DATA_DIR/IROS_Dataset/${GT[$seq]}/boundingbox.txt" \
        --interval "$interval" --json "$OUT_DIR/$seq.json" | tee "$OUT_DIR/$seq.eval"
    rates+=("$(python3 -c 'import json,sys; print("%.2f" % json.load(open(sys.argv[1]))["best_rate"])' "$OUT_DIR/$seq.json" 2> /dev/null || echo 0)")
    inside+=("$(python3 -c 'import json,sys; print("%.2f" % json.load(open(sys.argv[1]))["inside_rate"])' "$OUT_DIR/$seq.json" 2> /dev/null || echo 0)")
done

kill -INT "$ROSCORE_PID" 2> /dev/null; wait "$ROSCORE_PID" 2> /dev/null

mean=$(printf '%s\n' "${rates[@]}" | awk '{s += $1; n++} END {printf "%.2f", (n ? s/n : 0)}')
echo "[demo] detection rate per sequence [%]: ${rates[*]} (paper Table II: 96.30 98.70 100.00 100.00)"
echo "[demo] (info only) looser 'inside' reading per sequence [%]: ${inside[*]}"
echo "[demo] outputs in $OUT_DIR"
if [ "$status" -eq 0 ] && awk -v m="$mean" -v p="$PASS_MEAN" 'BEGIN {exit !(m >= p)}'; then
    echo "[demo] RESULT: PASS (mean detection rate $mean % >= $PASS_MEAN %; paper 98.75 %)"
else
    echo "[demo] RESULT: FAIL (mean detection rate $mean %, threshold $PASS_MEAN %; paper 98.75 %)"
    exit 1
fi
