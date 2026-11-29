#!/usr/bin/env bash
# Usage: scripts/package_submission.sh RESULTS_DIR DATA_DIR submission_task1_TEAM_NAME.zip
#
# Packages RESULTS_DIR/SEQ/trajectory.txt as seq11.txt through seq20.txt at the ZIP root.
# Each file has one pose per timestamps.csv row, in "timestamp_ms tx ty tz qx qy qz qw"
# order, with translation in meters and a unit quaternion in x, y, z, w order.
set -uo pipefail

if [[ $# -lt 3 ]]; then
    echo "usage: $0 RESULTS_DIR DATA_DIR submission_task1_TEAM_NAME.zip" >&2
    exit 2
fi
src=$1 data=$2 archive=$3
shift 3

case ${archive##*/} in
    submission_task1_?*.zip) ;;
    *) echo 'The archive name must be submission_task1_TEAM_NAME.zip.' >&2; exit 2 ;;
esac

seqs=(seq{11..20})
# Accept the old explicit sequence arguments when they specify the complete Task 1 set.
if (( $# )) && [[ $(printf '%s\n' "$@" | LC_ALL=C sort) != "$(printf '%s\n' "${seqs[@]}")" ]]; then
    echo 'The sequence list must contain seq11 through seq20 exactly once.' >&2
    exit 2
fi

if [[ -d $archive ]]; then
    printf 'The archive path %s is a directory.\n' "$archive" >&2
    exit 2
fi
destination=$(dirname -- "$archive")
mkdir -p -- "$destination" || exit 1
stage=$(mktemp -d "$destination/.task1.XXXXXXXX") || exit 1
trap 'rm -rf -- "$stage"' EXIT

if [[ -t 1 ]]; then
    green=$'\033[32m' red=$'\033[31m' reset=$'\033[0m'
else
    green="" red="" reset=""
fi

problems=0
files=()
for seq in "${seqs[@]}"; do
    trajectory=$src/$seq/trajectory.txt
    timestamps=$data/$seq/timestamps.csv
    file=$seq.txt
    if [[ ! -f $trajectory ]]; then
        result="missing $trajectory"
    elif [[ ! -f $timestamps ]]; then
        result="missing $timestamps"
    # Stage the rows from stdout and capture the pose count or error from stderr.
    elif result=$(LC_ALL=C awk '
        function finite(v, n, limit) {
            if (v !~ /^[-+]?([0-9]+\.?[0-9]*|\.[0-9]+)([eE][-+]?[0-9]+)?$/) return 0
            n = v + 0
            limit = 1.7976931348623157e308
            return n >= -limit && n <= limit
        }
        function fail(message) {
            print message > "/dev/stderr"
            failed = 1
            exit 1
        }
        { sub(/\r$/, "") }
        /^[[:space:]]*$/ { next }
        FILENAME == ARGV[1] {
            split($0, fields, ",")
            timestamp = fields[1]
            if (timestamp ~ /^"[^"]*"$/) timestamp = substr(timestamp, 2, length(timestamp) - 2)
            if (++csv_rows == 1 && timestamp == "timestamp_ms") next
            if (!finite(timestamp)) fail(sprintf("timestamps.csv line %d: invalid timestamp", FNR))
            expected[++frames] = timestamp
            next
        }
        {
            poses++
            if (NF != 8) fail(sprintf("line %d has %d values instead of 8", FNR, NF))
            for (k = 1; k <= 8; k++) if (!finite($k)) fail(sprintf("line %d: \"%s\" is not a finite number", FNR, $k))
            if (poses > frames) fail(sprintf("more poses than the %d frames in timestamps.csv", frames))
            d = $1 - expected[poses]
            if (d < -0.001 || d > 0.001) fail(sprintf("line %d: timestamp %s, expected %s (frame %d of timestamps.csv)", FNR, $1, expected[poses], poses))
            norm = sqrt($5 * $5 + $6 * $6 + $7 * $7 + $8 * $8)
            if (norm < 0.999 || norm > 1.001) fail(sprintf("line %d: quaternion norm %.6f", FNR, norm))
            printf "%s %s %s %s %s %s %s %s\n", expected[poses], $2, $3, $4, $5, $6, $7, $8
        }
        END {
            if (failed) exit 1
            if (!frames) fail("timestamps.csv has no frames")
            if (poses != frames) fail(sprintf("%d poses for %d frames in timestamps.csv", poses, frames))
            print poses > "/dev/stderr"
        }
    ' "$timestamps" "$trajectory" 2>&1 > "$stage/$file"); then
        printf '  %s  %s✓%s %s poses match timestamps.csv\n' "$seq" "$green" "$reset" "$result"
        files+=("$file")
        continue
    fi
    printf '  %s  %s✗ %s%s\n' "$seq" "$red" "$result" "$reset" >&2
    problems=$((problems + 1))
done

if ((problems)); then
    printf '\n%s%d of %d trajectories are invalid; %s was not written.%s\n' "$red" "$problems" "${#seqs[@]}" "$archive" "$reset" >&2
    exit 1
fi

(cd "$stage" && zip -q -X archive.zip "${files[@]}") || exit 1
mv -f -- "$stage/archive.zip" "$archive" || exit 1
printf '\n%sAll %d trajectories are valid.%s Wrote %s\n' "$green" "${#seqs[@]}" "$reset" "$archive"
unzip -l "$archive" | sed 's/^/  /'
