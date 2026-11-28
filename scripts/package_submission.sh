#!/usr/bin/env bash
# Usage: scripts/package_submission.sh RESULTS_DIR DATA_DIR ZIP SEQ...
#
# Checks RESULTS_DIR/SEQ/trajectory.txt against the Task 1 rules and, only if every file
# passes, writes ZIP with SEQ/trajectory.txt for each sequence. The rules (challenge slides,
# "Your mission"): one line per video frame, in the same order and with the same timestamps
# as timestamps.csv, each line "timestamp_ms tx ty tz qx qy qz qw" with translation in meters
# and a unit quaternion in x, y, z, w order.
set -uo pipefail

if [[ $# -lt 4 ]]; then
    echo "usage: $0 RESULTS_DIR DATA_DIR ZIP SEQ..." >&2
    exit 2
fi
src=$1 data=$2 zip=$3
shift 3

if [[ -t 1 ]]; then
    green=$'\033[32m' red=$'\033[31m' reset=$'\033[0m'
else
    green="" red="" reset=""
fi

problems=0
for seq in "$@"; do
    trajectory=$src/$seq/trajectory.txt
    timestamps=$data/$seq/timestamps.csv
    if [[ ! -f $trajectory ]]; then
        result="missing $trajectory"
    elif [[ ! -f $timestamps ]]; then
        result="missing $timestamps"
    else
        # Prints "ok N" or the first problem found.
        result=$(awk '
            function numeric(v) { return v ~ /^[-+]?([0-9]+\.?[0-9]*|\.[0-9]+)([eE][-+]?[0-9]+)?$/ }
            NR == FNR {
                sub(/\r$/, ""); split($0, f, ",")
                if (numeric(f[1])) expected[++frames] = f[1]
                next
            }
            {
                sub(/\r$/, "")
                if ($0 ~ /^[[:space:]]*$/) next
                line = FNR; poses++
                if (NF != 8) { fail(sprintf("line %d has %d values instead of 8", line, NF)) }
                for (k = 1; k <= 8; k++) if (!numeric($k)) fail(sprintf("line %d: \"%s\" is not a finite number", line, $k))
                if (poses > frames) fail(sprintf("more poses than the %d frames in timestamps.csv", frames))
                d = $1 - expected[poses]; if (d < 0) d = -d
                if (d > 0.001) fail(sprintf("line %d: timestamp %s, expected %s (frame %d of timestamps.csv)", line, $1, expected[poses], poses))
                norm = sqrt($5 * $5 + $6 * $6 + $7 * $7 + $8 * $8)
                if (norm < 0.999 || norm > 1.001) fail(sprintf("line %d: quaternion norm %.6f", line, norm))
            }
            function fail(message) { print message; failed = 1; exit }
            END {
                if (failed) exit
                if (frames == 0) print "timestamps.csv has no frames"
                else if (poses != frames) printf "%d poses for %d frames in timestamps.csv\n", poses, frames
                else print "ok " poses
            }
        ' "$timestamps" "$trajectory")
    fi
    if [[ $result == ok* ]]; then
        printf '  %s  %s✓%s %s poses match timestamps.csv\n' "$seq" "$green" "$reset" "${result#ok }"
    else
        printf '  %s  %s✗ %s%s\n' "$seq" "$red" "$result" "$reset"
        problems=$((problems + 1))
    fi
done

if ((problems)); then
    printf '\n%s%d of %d trajectories are invalid; %s was not written.%s\n' "$red" "$problems" "$#" "$zip" "$reset"
    exit 1
fi

mkdir -p "$(dirname "$zip")"
zip_abs=$(cd "$(dirname "$zip")" && pwd)/$(basename "$zip")
rm -f "$zip_abs"
files=()
for seq in "$@"; do files+=("$seq/trajectory.txt"); done
(cd "$src" && zip -q -X "$zip_abs" "${files[@]}") || exit 1
printf '\n%sAll %d trajectories are valid.%s Wrote %s:\n' "$green" "$#" "$reset" "$zip"
unzip -l "$zip_abs" | sed 's/^/  /'
