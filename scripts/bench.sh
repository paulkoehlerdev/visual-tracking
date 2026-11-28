#!/usr/bin/env bash
# Usage: scripts/bench.sh RESULTS_DIR DATA_DIR SEQ...
#
# Runs the Rust tracker on each sequence and shows a live progress line (overall bar, elapsed
# time, ETA and the tracker's current stage). After each sequence it prints the runtime and,
# when a reference exists, the mean position and orientation errors. At the end it prints the
# full table from scripts/bench_report.sh and saves it to RESULTS_DIR/report.md.
#
# Environment:
#   TRACK        tracker binary (default target/release/track)
#   TRACK_FLAGS  extra tracker flags, e.g. --refine-radial-distortion
#   SCORE        scorer binary (default target/release/score)
#   VERBOSE=1    stream the full tracker output instead of the progress line
# Each sequence's tracker output is kept in RESULTS_DIR/SEQ/track.log.
set -uo pipefail

if [[ $# -lt 3 ]]; then
    echo "usage: $0 RESULTS_DIR DATA_DIR SEQ..." >&2
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
out=$1 data=$2
shift 2
track=${TRACK:-target/release/track}
score=${SCORE:-target/release/score}
read -r -a flags <<<"${TRACK_FLAGS:-}"
verbose=${VERBOSE:-0}
total=$#

if [[ -t 1 ]]; then
    tty=1 green=$'\033[32m' red=$'\033[31m' dim=$'\033[2m' bold=$'\033[1m' reset=$'\033[0m' clear=$'\r\033[K'
else
    tty=0 green="" red="" dim="" bold="" reset="" clear=""
fi
spinner=(⠋ ⠙ ⠹ ⠸ ⠼ ⠴ ⠦ ⠧ ⠇ ⠏)

clock() { printf '%d:%02d' $(($1 / 60)) $(($1 % 60)); }

# Overall progress bar from a per-mille fraction.
bar() {
    local width=20 filled=$(($1 * 20 / 1000)) s="" k
    for ((k = 0; k < width; k++)); do
        if ((k < filled)); then s+="█"; else s+="░"; fi
    done
    printf '%s' "$s"
}

# Prints "pos_mm rot_deg" for a finished sequence, or nothing without a reference.
errors() {
    local reference=$data/$1/trajectory.txt estimate=$out/$1/trajectory.txt
    [[ -f $reference && -f $estimate ]] || return 0
    "$score" "$reference" "$estimate" 2>/dev/null | awk -F': ' '
        /^Mean position error/    { split($2, v, " "); pos = v[1] * 1000 }
        /^Mean orientation error/ { split($2, v, " "); rot = v[1] }
        END { if (pos != "") printf "%.3f %.4f\n", pos, rot }'
}

pid=""
trap 'if [[ -n $pid ]]; then kill "$pid" 2>/dev/null; fi; printf "\n%sInterrupted.%s\n" "$red" "$reset"; exit 130' INT TERM

i=0 completed=0 spent=0 failures=0 scored=0 pos_sum=0 rot_sum=0
bench_start=$SECONDS
for seq in "$@"; do
    i=$((i + 1))
    dir=$out/$seq log=$out/$seq/track.log
    label=$(printf '[%*d/%d] %s' ${#total} "$i" "$total" "$seq")

    if [[ ! -d $data/$seq ]]; then
        printf '%s  %s✗ no recording at %s%s\n' "$label" "$red" "$data/$seq" "$reset"
        failures=$((failures + 1))
        continue
    fi
    mkdir -p "$dir"
    rm -f "$dir/trajectory.txt" "$log"
    start=$SECONDS
    status=0

    if [[ $verbose == 1 ]]; then
        printf '%s%s%s\n' "$bold" "$label" "$reset"
        "$track" ${flags[@]+"${flags[@]}"} "$data/$seq" "$dir" 2>&1 | tee "$log"
        status=${PIPESTATUS[0]}
    else
        "$track" ${flags[@]+"${flags[@]}"} "$data/$seq" "$dir" >"$log" 2>&1 &
        pid=$!
        if ((tty)); then
            cols=$(tput cols 2>/dev/null || echo 100)
            frame=0
            while kill -0 "$pid" 2>/dev/null; do
                now=$((SECONDS - start))
                # Smooth overall progress: finished sequences plus the expected share of this one.
                units=$(((i - 1) * 1000))
                eta="estimating"
                if ((completed > 0)); then
                    avg=$((spent / completed))
                    if ((avg > 0)); then
                        share=$((now * 1000 / avg))
                        ((share > 950)) && share=950
                        units=$((units + share))
                    fi
                    left=$((avg * (total - i + 1) - now))
                    ((left < avg * (total - i))) && left=$((avg * (total - i)))
                    if ((left > 0)); then eta="~$(clock "$left")"; else eta="finishing"; fi
                fi
                plain=$label
                ((total > 1)) && plain+="  $(bar $((units / total)))"
                plain+="  ${spinner[frame % 10]} $(clock "$now")  ETA $eta"
                stage=$(tail -n 1 "$log" 2>/dev/null | tr -d '\r')
                room=$((cols - ${#plain} - 3))
                line=$plain
                ((room > 12)) && [[ -n $stage ]] && line+="  $dim${stage:0:room}$reset"
                printf '%s%s' "$clear" "$line"
                frame=$((frame + 1))
                sleep 0.2
            done
        else
            printf '%s  running…\n' "$label"
        fi
        wait "$pid" || status=$?
        pid=""
    fi

    elapsed=$((SECONDS - start))
    spent=$((spent + elapsed))
    completed=$((completed + 1))

    if ((status == 0)) && [[ -f $dir/trajectory.txt ]]; then
        summary=$(sed -nE 's/^([0-9]+) poses \(([0-9]+) gap-filled\), ([0-9]+) points from [0-9]+ image pairs, ([0-9.]+) s.*/\4 s, \1 poses, \2 filled, \3 points/p' "$log" | tail -n 1)
        [[ -z $summary ]] && summary="$(clock "$elapsed")"
        result=""
        read -r pos rot <<<"$(errors "$seq")"
        if [[ -n ${pos:-} ]]; then
            scored=$((scored + 1))
            pos_sum=$(awk -v a="$pos_sum" -v b="$pos" 'BEGIN { print a + b }')
            rot_sum=$(awk -v a="$rot_sum" -v b="$rot" 'BEGIN { print a + b }')
            running=$(awk -v p="$pos_sum" -v r="$rot_sum" -v n="$scored" 'BEGIN { printf "%.3f mm / %.4f°", p / n, r / n }')
            result=$(printf '  pos %s%s mm%s  rot %s%s°%s  %s(mean so far %s)%s' \
                "$bold" "$pos" "$reset" "$bold" "$rot" "$reset" "$dim" "$running" "$reset")
        fi
        printf '%s%s  %s✓%s %s%s\n' "$clear" "$label" "$green" "$reset" "$summary" "$result"
    else
        failures=$((failures + 1))
        last=$(grep -v '^[[:space:]]*$' "$log" 2>/dev/null | tail -n 1)
        printf '%s%s  %s✗ failed after %s (exit %d)%s  %s%s%s\n' \
            "$clear" "$label" "$red" "$(clock "$elapsed")" "$status" "$reset" "$dim" "$last" "$reset"
    fi
done

printf '\nFinished %d sequence(s) in %s' "$total" "$(clock $((SECONDS - bench_start)))"
((failures)) && printf ', %s%d failed%s' "$red" "$failures" "$reset"
printf '. Logs: %s/SEQ/track.log\n\n' "$out"

"$here/bench_report.sh" "$out" "$data" "$@" | tee "$out/report.md"
printf '\nSaved %s/report.md\n' "$out"
exit $((failures > 0))
