#!/bin/bash
#SBATCH -o /dss/dsshome1/0C/ge47pos2/kd-tree/all.%j.out
#SBATCH -e /dss/dsshome1/0C/ge47pos2/kd-tree/all.%j.err
#SBATCH -D /dss/dsshome1/0C/ge47pos2/kd-tree
#SBATCH -J Blauben-all
#SBATCH --get-user-env
#SBATCH --clusters=cm4
#SBATCH --partition=cm4_tiny
#SBATCH --nodes=1
#SBATCH --cpus-per-task=112
#SBATCH --mail-type=ALL
#SBATCH --mail-user=ben.frauenknecht@tum.de
#SBATCH --export=NONE
#SBATCH --qos=cm4_tiny
#SBATCH --time=12:00:00

# Runs all the other slurm_*.sh scripts one after another in this one job. A script that fails gets logged and
# skipped (its later steps too, e.g. no merge after a failed run), the next one still runs. Exit code is nonzero
# if any of them failed.
#
# Usage:
#   script/slurm_all.sh setup    # login node: setup of every script (needs internet)
#   sbatch script/slurm_all.sh   # compute node: run mode (default), every script's run + merge/check
#                                # all of them skip finished chunks, so just resubmit after a timeout
#   script/slurm_all.sh status   # status of every script
#   sbatch --export=SCRIPTS="cgal_comparison usage_example" script/slurm_all.sh   # only some of them
#   sbatch --export=BENCH_THREADS=56 script/slurm_all.sh   # env vars are handed through to every script
#
# Without slurm just call it directly, the #SBATCH lines are plain comments then:
#   script/slurm_all.sh setup && script/slurm_all.sh run

# no -e on purpose: a failing script must not end the whole job
set -uo pipefail

# sbatch runs a copy of this script, so rely on the submit dir (-D) instead of $0.
# outside slurm the script is the real one, so its location works from any cwd
if [[ -n "${SLURM_JOB_ID:-}" ]]; then
    KDTREE_DIR="${KDTREE_DIR:-$(pwd)}"
else
    KDTREE_DIR="${KDTREE_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
fi
export KDTREE_DIR
SCRIPT_DIR="$KDTREE_DIR/script"

# order: the plain benchmark first, the comparisons after, the quick usage example last
SCRIPTS="${SCRIPTS:-benchmark cgal_comparison pgm_comparison usage_example}"

# summary log next to the slurm .out, one line per step with its result
LOG_FILE="${LOG_FILE:-$KDTREE_DIR/slurm-all.${SLURM_JOB_ID:-local-$(date +%Y%m%d-%H%M%S)}.log}"

log() { echo "[$(date '+%F %T')] $*" | tee -a "$LOG_FILE"; }

# steps per script for a command. run also merges (and checks) where the script has that
steps_for() {
    local script="$1" command="$2"
    case "$command" in
        run)
            case "$script" in
                benchmark | usage_example) echo "run merge" ;;
                cgal_comparison) echo "run merge check" ;;
                *) echo "run" ;;
            esac ;;
        *) echo "$command" ;;
    esac
}

main() {
    local command="${1:-run}" failed=() name script step rc start
    case "$command" in
        run | setup | status) ;;
        *)
            echo "error: unknown command '$command'" >&2
            sed -n '/^# Usage:/,/^$/p' "$0" >&2
            exit 1 ;;
    esac
    log "slurm_all $command on $(hostname), scripts: $SCRIPTS"
    for name in $SCRIPTS; do
        script="$SCRIPT_DIR/slurm_$name.sh"
        if [[ ! -f "$script" ]]; then
            log "FAILED $name: $script not found"
            failed+=("$name")
            continue
        fi
        for step in $(steps_for "$name" "$command"); do
            log "start $name $step"
            start=$SECONDS
            # own bash process: the scripts use set -e and exit on errors, that must stay inside them
            bash "$script" "$step"
            rc=$?
            if ((rc != 0)); then
                log "FAILED $name $step (exit $rc after $((SECONDS - start)) s), skipping the rest of $name"
                failed+=("$name $step")
                break
            fi
            log "done $name $step ($((SECONDS - start)) s)"
        done
    done
    if ((${#failed[@]} > 0)); then
        log "finished with ${#failed[@]} failure(s):"
        for name in "${failed[@]}"; do log "  - $name"; done
        exit 1
    fi
    log "finished, all ok"
}

main "$@"
