#!/usr/bin/env bash
# Usage: scripts/bench_report.sh RESULTS_DIR DATA_DIR SEQ...
#
# Prints a Markdown table with runtime and accuracy for each sequence.
# - Runtime, poses and points come from RESULTS_DIR/SEQ/track.log (written by `make bench`).
# - Accuracy comes from the Rust scorer against DATA_DIR/SEQ/trajectory.txt, when that
#   reference exists. Set SCORE to use another scorer binary.
# Missing values show as "—". Works for any results directory laid out as SEQ/trajectory.txt,
# including older outputs such as results/ensemble.
set -euo pipefail

if [[ $# -lt 3 ]]; then
    echo "usage: $0 RESULTS_DIR DATA_DIR SEQ..." >&2
    exit 2
fi
out=$1 data=$2
shift 2
score=${SCORE:-target/release/score}

for seq in "$@"; do
    estimate=$out/$seq/trajectory.txt
    reference=$data/$seq/trajectory.txt
    log=$out/$seq/track.log
    note=""

    # time_s poses filled points
    run="- - - -"
    if [[ -f $log ]]; then
        parsed=$(sed -nE 's/^([0-9]+) poses \(([0-9]+) gap-filled\), ([0-9]+) points from [0-9]+ image pairs, ([0-9.]+) s.*/\4 \1 \2 \3/p' "$log" | tail -n 1)
        [[ -n $parsed ]] && run=$parsed
    fi

    # matched pos_mean pos_max pos_rmse rot_mean rot_rmse scale
    accuracy="- - - - - - -"
    if [[ ! -f $estimate ]]; then
        note="no output"
    elif [[ -f $reference ]]; then
        if scored=$("$score" "$reference" "$estimate" 2>&1); then
            accuracy=$(awk -F': ' '
                /^Matched frames/             { matched = $2 }
                /^Mean position error/        { split($2, v, " "); pos_mean = v[1] * 1000 }
                /^Max position error/         { split($2, v, " "); pos_max = v[1] * 1000 }
                /^Position RMSE/              { split($2, v, " "); pos_rmse = v[1] * 1000 }
                /^Mean orientation error/     { split($2, v, " "); rot_mean = v[1] }
                /^Orientation RMSE/           { split($2, v, " "); rot_rmse = v[1] }
                /^Position scale factor/      { scale = ($2 ~ /^[0-9.]+$/) ? sprintf("%.5f", $2) : "-" }
                END { printf "%s %.3f %.3f %.3f %.4f %.4f %s\n",
                             matched, pos_mean, pos_max, pos_rmse, rot_mean, rot_rmse, scale }
            ' <<<"$scored")
        else
            note="score failed"
            echo "$seq: $scored" >&2
        fi
    fi

    echo "$seq ${note:+(${note// /_})} $run $accuracy"
done | awk '
    # Input per line: seq [note] time poses filled points matched pos_mean pos_max pos_rmse rot_mean rot_rmse scale
    function cell(v) { return v == "-" ? "—" : v }
    {
        n++
        seq = $1; i = 2
        if ($2 ~ /^\(/) { gsub(/_/, " ", $2); seq = seq " " $2; i = 3 }
        row[n, 1] = seq
        for (c = 2; c <= 12; c++) row[n, c] = cell($(i + c - 2))
        # Means over the sequences that have a value.
        if ($(i) != "-") { time_sum += $(i); timed++ }
        if ($(i + 2) != "-") filled += $(i + 2)
        if ($(i + 5) != "-") {
            scored++
            for (c = 7; c <= 11; c++) sum[c] += $(i + c - 2)
            if ($(i + 10) != "-") { scale_sum += $(i + 10); scales++ }
        }
    }
    END {
        split("Seq|Time (s)|Poses|Filled|Points|Matched|Pos mean (mm)|Pos max (mm)|Pos RMSE (mm)|Rot mean (°)|Rot RMSE (°)|Scale", head, "|")
        for (c = 1; c <= 12; c++) row[0, c] = head[c]
        if (n > 1 || scored > 0) {
            m = n + 1
            row[m, 1] = "mean"
            row[m, 2] = timed ? sprintf("%.2f", time_sum / timed) : "—"
            for (c = 3; c <= 6; c++) row[m, c] = ""
            for (c = 7; c <= 11; c++)
                row[m, c] = scored ? sprintf(c <= 9 ? "%.3f" : "%.4f", sum[c] / scored) : "—"
            row[m, 12] = scales ? sprintf("%.5f", scale_sum / scales) : "—"
        } else m = n
        # Column widths (count UTF-8 characters, not bytes, so "°" and "—" align).
        for (r = 0; r <= m; r++) for (c = 1; c <= 12; c++) {
            len = ulen(row[r, c]); if (len > w[c]) w[c] = len
        }
        for (r = 0; r <= m; r++) {
            line = "|"
            for (c = 1; c <= 12; c++) line = line " " pad(row[r, c], w[c], c > 1) " |"
            print line
            if (r == 0) {
                line = "|"
                for (c = 1; c <= 12; c++) line = line " " dashes(w[c], c > 1) " |"
                print line
            }
        }
        printf "\nScored %d of %d sequences against a reference", scored, n
        if (timed) printf "; total tracking time %.1f s", time_sum
        if (timed) printf "; %d gap-filled poses", filled
        print "."
    }
    function ulen(s,   t) { t = s; return length(t) - gsub(/[\200-\277]/, "", t) }
    function pad(s, width, right,   fill) {
        fill = sprintf("%*s", width - ulen(s), "")
        return right ? fill s : s fill
    }
    function dashes(width, right,   d) {
        d = sprintf("%*s", width - (right ? 1 : 0), ""); gsub(/ /, "-", d)
        return right ? d ":" : d
    }
'
