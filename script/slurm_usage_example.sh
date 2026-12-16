#!/bin/bash
#SBATCH -o /dss/dsshome1/0C/ge47pos2/kd-tree/usage-example.%j.out
#SBATCH -e /dss/dsshome1/0C/ge47pos2/kd-tree/usage-example.%j.err
#SBATCH -D /dss/dsshome1/0C/ge47pos2/kd-tree
#SBATCH -J Blauben-usage-example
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

# Gravity simulation usage example (usage-examples/, gravity_sim): accuracy vs. brute force and a timing sweep.
# Same runs and same CSV layout as IDP_Report/src/idp_report/usage_example.py, so the report notebook picks the
# results up unchanged (figures/data/usage_example/{accuracy,timings}.csv).
#
# Usage:
#   script/slurm_usage_example.sh setup    # login node: cmake configure, fetches deps so it needs internet
#   sbatch script/slurm_usage_example.sh   # compute node: run mode (default), build + run all missing chunks
#                                          # rerun after a timeout to continue with the missing ones
#   script/slurm_usage_example.sh status   # show which chunks are done
#   script/slurm_usage_example.sh merge    # merge chunks into accuracy.csv and timings.csv
#   sbatch --export=PARTICLES="250 1000",SEEDS=42 script/slurm_usage_example.sh   # smaller sweep. merge only takes
#                                          # the chunks of the sweep it's told about, so pass the same values to merge
#   sbatch --export=BACKEND=omp script/slurm_usage_example.sh   # kd-tree thrust backend, default cpp like the report data
#
# Without slurm (laptop, workstation) just call it directly, the #SBATCH lines are plain comments then:
#   script/slurm_usage_example.sh setup && script/slurm_usage_example.sh run && script/slurm_usage_example.sh merge
# no `module` command -> compiler from PATH (or CC/CXX), repo dir from the script location

set -euo pipefail

# sbatch runs a copy of this script, so rely on the submit dir (-D) instead of $0.
# outside slurm the script is the real one, so its location works from any cwd
if [[ -n "${SLURM_JOB_ID:-}" ]]; then
    KDTREE_DIR="${KDTREE_DIR:-$(pwd)}"
else
    KDTREE_DIR="${KDTREE_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
fi
BUILD_ROOT="${BUILD_ROOT:-$KDTREE_DIR/build}"
BACKEND="${BACKEND:-cpp}"
RESULTS_DIR="${RESULTS_DIR:-$KDTREE_DIR/benchmark-results/usage-example-$BACKEND}"
CHUNK_DIR="$RESULTS_DIR/chunks"

# sweep settings, defaults are the ones behind the report data
PARTICLES="${PARTICLES:-250 500 1000 2000 4000 8000 16000}"
SEEDS="${SEEDS:-42 43 44}"
STEPS="${STEPS:-50}"
ACCURACY_PARTICLES="${ACCURACY_PARTICLES:-1000}"
ACCURACY_STEPS="${ACCURACY_STEPS:-200}"

# mode name (= the "mode" column, has to match usage_example.py) and its gravity_sim args, same index
TIMING_MODES=(
    "leaf clusters (adaptive rebuild)"
    "leaf clusters (rebuild every step)"
    "Barnes-Hut (θ=0.5)"
    "brute force"
)
TIMING_ARGS=(
    "--kd-tree --adaptive-rebuild"
    "--kd-tree --no-adaptive-rebuild"
    "--kd-tree --adaptive-rebuild --barnes-hut --theta 0.5"
    "--brute-force"
)
ACCURACY_MODES=(
    "leaf clusters"
    "Barnes-Hut (θ=1.0)"
    "Barnes-Hut (θ=0.5)"
    "Barnes-Hut (θ=0.3)"
)
ACCURACY_ARGS=(
    ""
    "--barnes-hut --theta 1.0"
    "--barnes-hut --theta 0.5"
    "--barnes-hut --theta 0.3"
)

# see slurm_benchmark.sh for why python must not be in MODULES
SETUP_MODULES="${SETUP_MODULES:-cmake gcc/15.2.0}"
MODULES="${MODULES:-cmake gcc/15.2.0}"

log() { echo "[$(date '+%F %T')] $*"; }

# usage: load_modules "<module list>"
# no module system (laptop, workstation) -> just use the compiler on PATH, or CC/CXX if set
load_modules() {
    if command -v module >/dev/null 2>&1; then
        module load $1
        export CC="${CC:-gcc}" CXX="${CXX:-g++}"
    else
        log "no module system, using the compiler from PATH (set CC/CXX to pick another one)"
    fi
    local cxx="${CXX:-c++}" lib
    # runtime libstdc++ has to match the compiler that built the binary, whatever else is on LD_LIBRARY_PATH.
    # clang/libc++ or macOS just echo the name back without a path, nothing to fix there
    lib="$("$cxx" -print-file-name=libstdc++.so 2>/dev/null || true)"
    if [[ "$lib" == /* && -e "$lib" ]]; then
        lib="$(dirname "$(readlink -f "$lib")")"
        export LD_LIBRARY_PATH="$lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        log "using $("$cxx" --version | head -n1), libstdc++ from $lib"
    else
        log "using $("$cxx" --version | head -n1)"
    fi
}

# cpu count without OMP_NUM_THREADS messing with it (nproc reads that), macOS has no nproc at all
cpu_count() {
    env -u OMP_NUM_THREADS -u OMP_THREAD_LIMIT nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || sysctl -n hw.ncpu
}

# bash 3.2 (macOS) has no ${x^^}
upper() { echo "$1" | tr '[:lower:]' '[:upper:]'; }

build_dir() { echo "$BUILD_ROOT/usage-example-$BACKEND"; }

# single config generators put it straight in the build dir, windows adds .exe
sim_bin() {
    local dir
    dir="$(build_dir)"
    if [[ -x "$dir/gravity_sim.exe" ]]; then echo "$dir/gravity_sim.exe"; else echo "$dir/gravity_sim"; fi
}

accuracy_chunk() { echo "$CHUNK_DIR/accuracy__m$1.csv"; }
timing_chunk() { echo "$CHUNK_DIR/timings__n$1__s$2__m$3.csv"; }

configure() {
    log "configuring $BACKEND"
    # the example is its own cmake project and pulls the library in as a subdirectory
    cmake -S "$KDTREE_DIR/usage-examples" -B "$(build_dir)" \
        -DCMAKE_BUILD_TYPE=Release \
        -DKD_TREE_PARALLELIZATION="$(upper "$BACKEND")" \
        -DKD_TREE_LOGGING_LEVEL=WARN
}

build() {
    [[ -f "$(build_dir)/cmake_install.cmake" ]] || { echo "error: $BACKEND not configured, run setup first" >&2; exit 1; }
    log "building $BACKEND"
    cmake --build "$(build_dir)" --target gravity_sim -j "${SLURM_CPUS_ON_NODE:-$(cpu_count)}"
}

# usage: sim_to_chunk <out> <prefix header> <prefix values> <columns|""> <gravity_sim args...>
# runs gravity_sim and keeps the per step rows of its stdout as csv: prefix values first, then the
# picked columns (by name, from the "step,..." header it prints), all columns if <columns> is empty.
# first line of the chunk is the csv header, merge keeps the first one
sim_to_chunk() {
    local out="$1" prefix_header="$2" prefix_values="$3" columns="$4"
    shift 4
    local tmp
    tmp="$(mktemp -d)"
    # own cwd so stray output dirs don't land in the repo. stdout to a file first: piping straight
    # into awk would SIGPIPE the sim when awk stops reading, and pipefail turns that into a failure
    if ! (cd "$tmp" && "$(sim_bin)" "$@" >"$tmp/stdout"); then
        rm -rf "$tmp"
        echo "error: gravity_sim $* failed" >&2
        return 1
    fi
    awk -F, -v ph="$prefix_header" -v pv="$prefix_values" -v cols="$columns" '
        { sub(/\r$/, "") }
        !seen && /^step,/ {
            n = split(cols == "" ? $0 : cols, pick, ",")
            for (i = 1; i <= NF; i++) idx[$i] = i
            line = ph
            for (j = 1; j <= n; j++) {
                if (!(pick[j] in idx)) { print "missing column " pick[j] > "/dev/stderr"; exit 2 }
                line = line "," pick[j]
            }
            print line
            seen = 1
            next
        }
        seen && /^[0-9]+,/ {
            line = pv
            for (j = 1; j <= n; j++) line = line "," $(idx[pick[j]])
            print line
            rows++
            next
        }
        seen { exit }
        END { if (rows == 0) { print "no step rows in the output" > "/dev/stderr"; exit 3 } }
    ' "$tmp/stdout" >"$out.part" || { rm -rf "$tmp"; echo "error: could not parse gravity_sim $* output" >&2; return 1; }
    rm -rf "$tmp"
    # .part first so a job killed mid-run doesn't leave a half chunk around
    mv "$out.part" "$out"
}

# runs the missing chunks, finished ones are skipped
run() {
    # only matters for BACKEND=omp. no inherited OMP_NUM_THREADS, no pinning, see slurm_benchmark.sh
    export OMP_NUM_THREADS="${BENCH_THREADS:-${SLURM_CPUS_ON_NODE:-$(cpu_count)}}"
    unset OMP_PROC_BIND OMP_PLACES
    log "host $(hostname), backend $BACKEND, OMP_NUM_THREADS=$OMP_NUM_THREADS"
    [[ -x "$(sim_bin)" ]] || { echo "error: $BACKEND build is missing" >&2; exit 1; }
    mkdir -p "$CHUNK_DIR"

    # accuracy first, it's short and the report needs it no matter how far the sweep gets
    local m out n s
    for m in "${!ACCURACY_MODES[@]}"; do
        out="$(accuracy_chunk "$m")"
        [[ -s "$out" ]] && continue
        log "accuracy: ${ACCURACY_MODES[$m]}, $ACCURACY_PARTICLES particles, $ACCURACY_STEPS steps"
        # args unquoted on purpose, they're space separated flag lists
        sim_to_chunk "$out" "mode,particles" "${ACCURACY_MODES[$m]},$ACCURACY_PARTICLES" "" \
            --particles "$ACCURACY_PARTICLES" --steps "$ACCURACY_STEPS" --compare-accuracy ${ACCURACY_ARGS[$m]}
    done

    for n in $PARTICLES; do
        for s in $SEEDS; do
            for m in "${!TIMING_MODES[@]}"; do
                out="$(timing_chunk "$n" "$s" "$m")"
                [[ -s "$out" ]] && continue
                log "timings: ${TIMING_MODES[$m]}, n=$n, seed=$s"
                sim_to_chunk "$out" "mode,particles,seed" "${TIMING_MODES[$m]},$n,$s" "step,elapsed_ms,clusters,rebuilt" \
                    --particles "$n" --steps "$STEPS" --seed "$s" --output-interval 0 ${TIMING_ARGS[$m]}
                # same summary line usage_example.py prints
                awk -F, -v name="${TIMING_MODES[$m]}" -v n="$n" -v s="$s" \
                    'NR > 1 { sum += $5; rows++ } END { printf "  %-36s n=%6d seed=%s: %10.3f ms/step\n", name, n, s, sum / rows }' "$out"
            done
        done
    done
    log "all chunks done, now run: $0 merge"
}

# usage: merge_chunks <out> <chunk files...>, header from the first chunk, data rows from all
merge_chunks() {
    local out="$1"
    shift
    awk 'FNR == 1 && NR != 1 { next } { print }' "$@" >"$out.part"
    mv "$out.part" "$out"
    log "$out: $(($(wc -l <"$out") - 1)) rows from $# chunks"
}

# same row order as usage_example.py: accuracy per mode, timings per particles -> seed -> mode
merge() {
    local files=() missing=0 m n s f
    for m in "${!ACCURACY_MODES[@]}"; do
        f="$(accuracy_chunk "$m")"
        if [[ -s "$f" ]]; then files+=("$f"); else missing=$((missing + 1)); fi
    done
    [[ ${#files[@]} -gt 0 ]] && merge_chunks "$RESULTS_DIR/accuracy.csv" "${files[@]}"
    files=()
    for n in $PARTICLES; do
        for s in $SEEDS; do
            for m in "${!TIMING_MODES[@]}"; do
                f="$(timing_chunk "$n" "$s" "$m")"
                if [[ -s "$f" ]]; then files+=("$f"); else missing=$((missing + 1)); fi
            done
        done
    done
    [[ ${#files[@]} -gt 0 ]] && merge_chunks "$RESULTS_DIR/timings.csv" "${files[@]}"
    if ((missing > 0)); then
        echo "error: $missing chunks missing, rerun the job first ($0 status)" >&2
        exit 1
    fi
    echo "copy $RESULTS_DIR/{accuracy,timings}.csv to IDP_Report/figures/data/usage_example/"
}

status() {
    if [[ -x "$(sim_bin)" ]]; then echo "$BACKEND: built"; else echo "$BACKEND: not built"; fi
    local done=0 total=0 m n s
    for m in "${!ACCURACY_MODES[@]}"; do
        total=$((total + 1))
        [[ -s "$(accuracy_chunk "$m")" ]] && done=$((done + 1))
    done
    echo "accuracy: $done/$total chunks done"
    done=0 total=0
    for n in $PARTICLES; do
        for s in $SEEDS; do
            for m in "${!TIMING_MODES[@]}"; do
                total=$((total + 1))
                [[ -s "$(timing_chunk "$n" "$s" "$m")" ]] && done=$((done + 1))
            done
        done
    done
    echo "timings: $done/$total chunks done"
}

case "${1:-}" in
    ""|run) load_modules "$MODULES"; build; run ;;
    setup) load_modules "$SETUP_MODULES"; configure ;;
    status) status ;;
    merge) merge ;;
    *)
        # say what was wrong, otherwise a typo'd sbatch line just dumps the usage into the .out
        echo "error: unknown command '$1' (args: $*)" >&2
        # classic: sbatch script.sh --time ... hands --time to the script, not to sbatch
        [[ "$1" == -* ]] && echo "hint: sbatch options go before the script, e.g. sbatch $1 ... script/slurm_usage_example.sh" >&2
        sed -n '/^# Usage:/,/^$/p' "$0" >&2
        exit 1 ;;
esac
