#!/bin/bash
#SBATCH -o /dss/dsshome1/0C/ge47pos2/kd-tree/pgm-comparison.%j.out
#SBATCH -e /dss/dsshome1/0C/ge47pos2/kd-tree/pgm-comparison.%j.err
#SBATCH -D /dss/dsshome1/0C/ge47pos2/kd-tree
#SBATCH -J Blauben-pgm-comparison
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

# Polyhedral gravity model with its bundled kd-tree (PG main) vs. the PG branch that links this kd-tree library.
# Both run the same benchmark (script/pgm_comparison) on the same node, once per thrust backend.
#
# Usage:
#   script/slurm_pgm_comparison.sh setup    # login node: PG worktrees + cmake configure, fetches deps so it needs internet
#   sbatch script/slurm_pgm_comparison.sh   # compute node: run mode (default), build + run all missing results
#                                           # rerun after a timeout to continue with the missing ones
#   script/slurm_pgm_comparison.sh status   # show which results are done
#   sbatch --export=BENCH_THREADS=56 script/slurm_pgm_comparison.sh   # other thread count, default is all allocated cpus
#   sbatch --export=GDB=1 script/slurm_pgm_comparison.sh   # run under gdb, backtrace of all threads on a crash
#
# Without slurm (laptop, workstation) just call it directly, the #SBATCH lines are plain comments then:
#   script/slurm_pgm_comparison.sh setup && script/slurm_pgm_comparison.sh run
#   BENCH_THREADS=8 script/slurm_pgm_comparison.sh run   # threads default to all cpus of the machine
# no `module` command -> compiler from PATH (or CC/CXX), repo dir from the script location

set -euo pipefail

# sbatch runs a copy of this script, so rely on the submit dir (-D) instead of $0.
# outside slurm the script is the real one, so its location works from any cwd
if [[ -n "${SLURM_JOB_ID:-}" ]]; then
    KDTREE_DIR="${KDTREE_DIR:-$(pwd)}"
else
    KDTREE_DIR="${KDTREE_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
fi
PG_DIR="${PG_DIR:-$KDTREE_DIR/../polyhedral-gravity-model}"
BUILD_ROOT="${BUILD_ROOT:-$KDTREE_DIR/build}"
RESULTS_DIR="${RESULTS_DIR:-$KDTREE_DIR/benchmark-results/pgm-comparison}"

# bundled = PG with the old kd-tree in its own sources, library = PG linking this repo's kd-tree
PG_REF_bundled="${PG_REF_bundled:-main}"
PG_REF_library="${PG_REF_library:-Blauben/enh/include-cmake-kd-tree}"
VARIANTS=(bundled library)
BACKENDS=(cpp omp)

# benchmark settings
REPETITIONS="${REPETITIONS:-5}"
FILTER="${FILTER:-.}"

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
    # make sure the runtime libstdc++ is the one belonging to the compiler that built the binary,
    # regardless of what other modules or the environment put on LD_LIBRARY_PATH.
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

# which cpus we may run on, only linux has this in /proc
show_affinity() {
    grep Cpus_allowed_list /proc/self/status 2>/dev/null || true
}

# bash 3.2 (macOS) has no ${x^^}
upper() { echo "$1" | tr '[:lower:]' '[:upper:]'; }

src_dir() { echo "$BUILD_ROOT/pgm-src-$1"; }
build_dir() { echo "$BUILD_ROOT/pgm-$1-$2"; }
result_file() { echo "$RESULTS_DIR/pgm-$1-$2.json"; }

# one detached worktree per variant, so main and the branch can be built side by side
checkout() {
    [[ -d "$PG_DIR/.git" ]] || { echo "error: no polyhedral-gravity-model checkout at $PG_DIR (set PG_DIR)" >&2; exit 1; }
    # build dir got wiped but git still remembers the worktrees, forget the dead ones
    git -C "$PG_DIR" worktree prune
    for v in "${VARIANTS[@]}"; do
        local ref="PG_REF_$v" dir commit
        dir="$(src_dir "$v")"
        # a fresh clone only has origin/<branch> for anything but main, so fall back to that
        commit="$(git -C "$PG_DIR" rev-parse --verify --quiet "${!ref}^{commit}" \
            || git -C "$PG_DIR" rev-parse --verify --quiet "origin/${!ref}^{commit}")" \
            || { echo "error: neither ${!ref} nor origin/${!ref} exists in $PG_DIR (git fetch?)" >&2; exit 1; }
        # check .git, not the dir, or a leftover empty dir makes git walk up into kd-tree itself
        if [[ -e "$dir/.git" ]]; then
            git -C "$dir" checkout --detach "$commit"
        else
            git -C "$PG_DIR" worktree add --detach "$dir" "$commit"
        fi
        log "$v: PG ${!ref} at $(git -C "$dir" rev-parse --short HEAD)"
    done
    log "kd-tree for the library variant: $KDTREE_DIR at $(git -C "$KDTREE_DIR" rev-parse --short HEAD)"
}

configure() {
    for v in "${VARIANTS[@]}"; do
        for b in "${BACKENDS[@]}"; do
            log "configuring $v/$b"
            local extra=()
            # point PG's FetchContent at this checkout instead of the release tag in its cmake/kd-tree.cmake
            [[ "$v" == library ]] && extra+=(-DFETCHCONTENT_SOURCE_DIR_KDTREE="$KDTREE_DIR")
            cmake -S "$KDTREE_DIR/script/pgm_comparison" -B "$(build_dir "$v" "$b")" \
                -DCMAKE_BUILD_TYPE=Release \
                -DPG_SOURCE_DIR="$(src_dir "$v")" \
                -DPG_VARIANT="$v" \
                -DPOLYHEDRAL_GRAVITY_PARALLELIZATION="$(upper "$b")" \
                "${extra[@]}"
        done
    done
}

build() {
    for v in "${VARIANTS[@]}"; do
        for b in "${BACKENDS[@]}"; do
            [[ -f "$(build_dir "$v" "$b")/cmake_install.cmake" ]] || { echo "error: $v/$b not configured, run setup first" >&2; exit 1; }
            log "building $v/$b"
            cmake --build "$(build_dir "$v" "$b")" --target pgm_comparison -j "${SLURM_CPUS_ON_NODE:-$(cpu_count)}"
        done
    done
}

# runs the missing results, finished ones are skipped
# GDB=1 needs gdb on the compute node, which isn't there by default -> try the module,
# and bail before the build instead of after it
need_gdb() {
    [[ "${GDB:-0}" == 1 ]] || return 0
    command -v gdb >/dev/null 2>&1 || { command -v module >/dev/null 2>&1 && module load "${GDB_MODULE:-gdb}" || true; }
    command -v gdb >/dev/null 2>&1 || { echo "error: GDB=1 but no gdb found (tried module '${GDB_MODULE:-gdb}', set GDB_MODULE)" >&2; exit 1; }
    log "using $(gdb --version | head -n1)"
}

run() {
    # same thread handling as slurm_benchmark.sh: no inherited OMP_NUM_THREADS, no pinning
    export OMP_NUM_THREADS="${BENCH_THREADS:-${SLURM_CPUS_ON_NODE:-$(cpu_count)}}"
    unset OMP_PROC_BIND OMP_PLACES
    show_affinity
    log "host $(hostname), OMP_NUM_THREADS=$OMP_NUM_THREADS"
    mkdir -p "$RESULTS_DIR"
    # backend outer, variant inner, so bundled and library of one backend run back to back
    for b in "${BACKENDS[@]}"; do
        for v in "${VARIANTS[@]}"; do
            local bin out
            bin="$(build_dir "$v" "$b")/pgm_comparison"
            out="$(result_file "$v" "$b")"
            [[ -x "$bin" ]] || { echo "error: $v/$b build is missing" >&2; exit 1; }
            [[ -s "$out" ]] && continue
            log "$v/$b"
            # GDB=1 runs it under gdb, so a crash leaves a backtrace of all threads in the .out
            local wrap=()
            [[ "${GDB:-0}" == 1 ]] && wrap=(gdb -q -batch -return-child-result -ex run -ex "thread apply all bt 25" --args)
            # .part first so a job killed mid-run doesn't leave a broken json around
            "${wrap[@]}" "$bin" \
                --benchmark_filter="$FILTER" \
                --benchmark_repetitions="$REPETITIONS" \
                --benchmark_out="$out.part" \
                --benchmark_out_format=json \
                --benchmark_format=console
            mv "$out.part" "$out"
        done
    done
    log "all done, copy $RESULTS_DIR/pgm-*.json to IDP_Report/figures/data/benchmarks/"
}

status() {
    for b in "${BACKENDS[@]}"; do
        for v in "${VARIANTS[@]}"; do
            if [[ -s "$(result_file "$v" "$b")" ]]; then
                echo "$v/$b: done"
            elif [[ -x "$(build_dir "$v" "$b")/pgm_comparison" ]]; then
                echo "$v/$b: built, not run"
            else
                echo "$v/$b: not built"
            fi
        done
    done
}

case "${1:-}" in
    ""|run) load_modules "$MODULES"; need_gdb; build; run ;;
    setup) load_modules "$SETUP_MODULES"; checkout; configure ;;
    status) status ;;
    *)
        # say what was wrong, otherwise a typo'd sbatch line just dumps the usage into the .out
        echo "error: unknown command '$1' (args: $*)" >&2
        # classic: sbatch script.sh --time ... hands --time to the script, not to sbatch
        [[ "$1" == -* ]] && echo "hint: sbatch options go before the script, e.g. sbatch $1 ... script/slurm_pgm_comparison.sh" >&2
        sed -n '/^# Usage:/,/^$/p' "$0" >&2
        exit 1 ;;
esac
