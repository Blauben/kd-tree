#!/bin/bash
#SBATCH -o /dss/dsshome1/0C/ge47pos2/kd-tree/cgal-comparison.%j.out
#SBATCH -e /dss/dsshome1/0C/ge47pos2/kd-tree/cgal-comparison.%j.err
#SBATCH -D /dss/dsshome1/0C/ge47pos2/kd-tree
#SBATCH -J Blauben-cgal-comparison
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

# kd-tree vs. CGAL AABB tree (script/cgal_comparison), one build per kd-tree backend. CGAL itself is serial in both.
#
# Usage:
#   script/slurm_cgal_comparison.sh setup    # login node: meshes (python + open3d) + cmake configure, fetches
#                                            # CGAL/Boost/benchmark so it needs internet
#   sbatch script/slurm_cgal_comparison.sh   # compute node: run mode (default), build + run all missing chunks
#                                            # rerun after a timeout to continue with the missing chunks
#   script/slurm_cgal_comparison.sh status   # show which chunks are done
#   script/slurm_cgal_comparison.sh merge    # merge chunks into one json per backend
#   script/slurm_cgal_comparison.sh check    # kd hit counts vs CGAL in the merged jsons, nonzero exit on mismatch
#   sbatch --export=BENCH_THREADS=56 script/slurm_cgal_comparison.sh   # other thread count, default is all allocated cpus
#   sbatch --export=FILTER='/(0|4|9)/' script/slurm_cgal_comparison.sh   # only some sizes (regex on the benchmark name).
#                                                                        # use a fresh RESULTS_DIR, finished chunks are
#                                                                        # skipped whatever FILTER says
#
# Without slurm (laptop, workstation) just call it directly, the #SBATCH lines are plain comments then:
#   script/slurm_cgal_comparison.sh setup && script/slurm_cgal_comparison.sh run
#   BENCH_THREADS=8 script/slurm_cgal_comparison.sh run   # threads default to all cpus of the machine
# no `module` command -> compiler from PATH (or CC/CXX), repo dir from the script location
# Already have the scaled meshes somewhere? MESH_DIR=<dir> script/slurm_cgal_comparison.sh setup skips generating them.

set -euo pipefail

# sbatch runs a copy of this script, so rely on the submit dir (-D) instead of $0.
# outside slurm the script is the real one, so its location works from any cwd
if [[ -n "${SLURM_JOB_ID:-}" ]]; then
    KDTREE_DIR="${KDTREE_DIR:-$(pwd)}"
else
    KDTREE_DIR="${KDTREE_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
fi
BUILD_ROOT="${BUILD_ROOT:-$KDTREE_DIR/build}"
RESULTS_DIR="${RESULTS_DIR:-$KDTREE_DIR/benchmark-results/cgal-comparison}"
# own build dir just for the meshes, so the benchmark builds never need python
MESH_BUILD_DIR="$BUILD_ROOT/cgal-meshes"
MESH_DIR="${MESH_DIR:-$MESH_BUILD_DIR/resources}"

BACKENDS=(cpp omp)

# benchmark settings
REPETITIONS="${REPETITIONS:-5}"
FILTER="${FILTER:-.}"

# see slurm_benchmark.sh for why python must not be in MODULES (old libstdc++ on LD_LIBRARY_PATH)
SETUP_MODULES="${SETUP_MODULES:-cmake gcc/15.2.0 python/3.10.12-extended}"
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

# which cpus we may run on, only linux has this in /proc
show_affinity() {
    grep Cpus_allowed_list /proc/self/status 2>/dev/null || true
}

# bash 3.2 (macOS) has no ${x^^}
upper() { echo "$1" | tr '[:lower:]' '[:upper:]'; }

build_dir() { echo "$BUILD_ROOT/cgal-$1"; }
chunk_file() { echo "$RESULTS_DIR/$1/${2//\//__}.json"; }
merged_file() { echo "$RESULTS_DIR/cgal-comparison-$1.json"; }

# biggest Eros mesh there = generation went through
meshes_present() { ls "$MESH_DIR"/*_scaled-1262665.* >/dev/null 2>&1; }

meshes() {
    if meshes_present; then
        log "meshes already in $MESH_DIR"
        return
    fi
    log "generating the scaled meshes into $MESH_DIR (python + open3d, takes a while)"
    cmake -S "$KDTREE_DIR/script/cgal_comparison" -B "$MESH_BUILD_DIR" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$MESH_BUILD_DIR" --target scale_test_meshes
    meshes_present || { echo "error: mesh generation finished but $MESH_DIR has no meshes" >&2; exit 1; }
}

configure() {
    for b in "${BACKENDS[@]}"; do
        log "configuring $b"
        cmake -S "$KDTREE_DIR/script/cgal_comparison" -B "$(build_dir "$b")" \
            -DCMAKE_BUILD_TYPE=Release \
            -DKD_TREE_PARALLELIZATION="$(upper "$b")" \
            -DKD_TREE_MESH_DIR="$MESH_DIR"
    done
}

build() {
    for b in "${BACKENDS[@]}"; do
        # CMakeCache.txt also survives a failed configure, this one is only written on success
        [[ -f "$(build_dir "$b")/cmake_install.cmake" ]] || { echo "error: $b not configured, run setup first" >&2; exit 1; }
        log "building $b"
        cmake --build "$(build_dir "$b")" --target cgal_comparison -j "${SLURM_CPUS_ON_NODE:-$(cpu_count)}"
    done
    meshes_present || { echo "error: no meshes in $MESH_DIR, run setup first" >&2; exit 1; }
}

# full benchmark names matching FILTER
list_tests() {
    "$(build_dir "$1")/cgal_comparison" --benchmark_list_tests --benchmark_filter="$FILTER"
}

# list "<mesh>/<impl>" pairs matching FILTER
list_chunks() {
    list_tests "$1" | awk -F/ '{print $1"/"$2}' | sort -u
}

# runs the missing chunks, finished ones are skipped
run() {
    # same thread handling as slurm_benchmark.sh: no inherited OMP_NUM_THREADS (login env sets 1), no pinning
    export OMP_NUM_THREADS="${BENCH_THREADS:-${SLURM_CPUS_ON_NODE:-$(cpu_count)}}"
    unset OMP_PROC_BIND OMP_PLACES
    show_affinity
    # git isn't on PATH on the compute nodes (--export=NONE), so the revision is optional
    local rev=unknown
    if command -v git >/dev/null 2>&1; then
        rev="$(git -C "$KDTREE_DIR" rev-parse --short HEAD 2>/dev/null || echo unknown)"
    fi
    log "host $(hostname), OMP_NUM_THREADS=$OMP_NUM_THREADS, kd-tree $rev"
    for b in "${BACKENDS[@]}"; do
        local bin="$(build_dir "$b")/cgal_comparison"
        [[ -x "$bin" ]] || { echo "error: $b build is missing" >&2; exit 1; }
        mkdir -p "$RESULTS_DIR/$b"
        # a failing binary inside <<< isn't noticed, so grab the lists first
        local tests chunks
        tests="$(list_tests "$b")"
        [[ -n "$tests" ]] || { echo "error: $b lists no benchmarks for FILTER=$FILTER, binary broken?" >&2; exit 1; }
        chunks="$(awk -F/ '{print $1"/"$2}' <<<"$tests" | sort -u)"
        while read -r chunk; do
            local out filter
            out="$(chunk_file "$b" "$chunk")"
            [[ -s "$out" ]] && continue
            log "$b: $chunk"
            # benchmark only takes one regex, so spell out the chunk's FILTERed names (only [A-Za-z0-9_/] in there)
            filter="^($(grep "^${chunk}/" <<<"$tests" | paste -sd'|'))\$"
            # .part first so a job killed mid-chunk doesn't leave a broken json around
            "$bin" \
                --benchmark_filter="$filter" \
                --benchmark_repetitions="$REPETITIONS" \
                --benchmark_out="$out.part" \
                --benchmark_out_format=json \
                --benchmark_format=console
            # a filter that matches nothing still exits 0, don't let that count as done
            grep -q '"name"' "$out.part" || { echo "error: $b: $chunk produced no results" >&2; exit 1; }
            mv "$out.part" "$out"
        done <<<"$chunks"
    done
    log "all chunks done, now run: $0 merge && $0 check"
}

status() {
    for b in "${BACKENDS[@]}"; do
        if [[ ! -x "$(build_dir "$b")/cgal_comparison" ]]; then
            echo "$b: not built yet"
            continue
        fi
        local done=0 total=0
        while read -r chunk; do
            total=$((total + 1))
            [[ -s "$(chunk_file "$b" "$chunk")" ]] && done=$((done + 1))
        done < <(list_chunks "$b")
        echo "$b: $done/$total chunks done"
    done
}

merge() {
    for b in "${BACKENDS[@]}"; do
        python3 - "$RESULTS_DIR/$b" "$(merged_file "$b")" <<'EOF'
import json, sys
from pathlib import Path

chunk_dir, out = Path(sys.argv[1]), Path(sys.argv[2])
chunks = sorted(chunk_dir.glob("*.json"))
if not chunks:
    sys.exit(f"no chunks in {chunk_dir}")
merged = None
for path in chunks:
    data = json.loads(path.read_text())
    if merged is None:
        merged = data
    else:
        merged["benchmarks"].extend(data["benchmarks"])
out.write_text(json.dumps(merged, indent=2))
print(f"{out}: {len(merged['benchmarks'])} entries from {len(chunks)} chunks")
EOF
    done
}

# every kd Query/BuildAndQuery has to report the same hits as CGAL_SC for the same mesh + size
check() {
    local files=()
    for b in "${BACKENDS[@]}"; do files+=("$(merged_file "$b")"); done
    python3 - "${files[@]}" <<'EOF'
import json, sys

bad = 0
for path in sys.argv[1:]:
    hits = {}
    for b in json.load(open(path))["benchmarks"]:
        if b.get("run_type") == "aggregate" or b.get("error_occurred") or "intersections" not in b:
            continue
        mesh, impl, phase, size = b["name"].split("/")[:4]
        hits.setdefault((mesh, phase, size), {})[impl] = b["intersections"]
    checked = 0
    for (mesh, phase, size), by_impl in sorted(hits.items()):
        if "KDTree" in by_impl and "CGAL_SC" in by_impl:
            checked += 1
            if by_impl["KDTree"] != by_impl["CGAL_SC"]:
                bad += 1
                print(f"{path}: {mesh}/{phase}/{size} kd {by_impl['KDTree']} vs CGAL {by_impl['CGAL_SC']}")
    print(f"{path}: {checked} kd/CGAL pairs checked")
print("hit mismatches:", bad)
sys.exit(1 if bad else 0)
EOF
}

case "${1:-}" in
    ""|run) load_modules "$MODULES"; build; run ;;
    setup) load_modules "$SETUP_MODULES"; meshes; configure ;;
    status) load_modules "$MODULES"; status ;;
    merge) merge ;;
    check) check ;;
    *)
        # say what was wrong, otherwise a typo'd sbatch line just dumps the usage into the .out
        echo "error: unknown command '$1' (args: $*)" >&2
        # classic: sbatch script.sh --time ... hands --time to the script, not to sbatch
        [[ "$1" == -* ]] && echo "hint: sbatch options go before the script, e.g. sbatch $1 ... script/slurm_cgal_comparison.sh" >&2
        sed -n '/^# Usage:/,/^$/p' "$0" >&2
        exit 1 ;;
esac
