// Polyhedral gravity model integrity check, bundled kd-tree (PG main) vs. linked kd-tree library (PG branch).
// Same source builds against both checkouts, CMake sets PG_BUNDLED_KDTREE for the old one.
// The check shoots one ray per face through the mesh, so it is the only place in PG that uses the tree.
#include "polyhedralGravity/model/Polyhedron.h"

#include <benchmark/benchmark.h>

#include <array>
#include <memory>
#include <set>
#include <string>
#include <utility>

namespace {
    using namespace polyhedralGravity;

    // scaled meshes both PG versions ship in example-config/data, same sizes as the kd-tree suite
    constexpr std::array MESH_SIZES{1000, 1732, 3000, 5196, 9000, 15588, 27000, 46765, 81000, 140296};
    constexpr long LAST_SIZE_INDEX = static_cast<long>(MESH_SIZES.size()) - 1;
    // brute force is quadratic, stop where the kd-tree suite stops QUADRATIC as well
    constexpr long NO_TREE_LAST_SIZE_INDEX = 7;

    // display name -> file prefix
    const std::array<std::pair<std::string, std::string>, 2> MESHES{{
            {"ErosPolyhedron", "Eros"},
            {"SpherePolyhedron", "sphere"},
    }};

    PolyhedralSource loadMesh(const std::string &filePrefix, const long sizeIndex) {
        const std::string base = std::string{PG_MESH_DIR} + "/" + filePrefix + "_scaled-" + std::to_string(MESH_SIZES.at(sizeIndex));
        return MeshReader::getPolyhedralSource({base + ".node", base + ".face"});
    }

    // integrity DISABLE so the constructor doesn't already run the check (and build the tree) itself
    Polyhedron makePolyhedron(const PolyhedralSource &source) {
        return {source, 1.0, NormalOrientation::OUTWARDS, PolyhedronIntegrity::DISABLE, MetricUnit::METER};
    }

    // both versions should agree on this, 0 for the shipped meshes
    void reportResult(benchmark::State &state, const std::pair<NormalOrientation, std::set<size_t>> &result, const size_t faces) {
        state.counters["violations"] = static_cast<double>(result.second.size());
        state.SetComplexityN(static_cast<benchmark::ComplexityN>(faces));
    }

    // fresh polyhedron each iteration so the tree is cold, but its setup isn't timed,
    // only the lazy tree build and all ray queries are
    void BM_LazyCheck(benchmark::State &state, const std::string &filePrefix) {
        const auto source = loadMesh(filePrefix, state.range(0));
        std::pair<NormalOrientation, std::set<size_t>> result;
        size_t faces = 0;
        for (auto _: state) {
            state.PauseTiming();
            auto polyhedron = std::make_unique<Polyhedron>(source, 1.0, NormalOrientation::OUTWARDS, PolyhedronIntegrity::DISABLE,
                                                           MetricUnit::METER);
            state.ResumeTiming();
            result = polyhedron->checkPlaneUnitNormalOrientation();
            faces = polyhedron->countFaces();
            benchmark::DoNotOptimize(result);
            benchmark::ClobberMemory();
            // don't time tearing down the tree either
            state.PauseTiming();
            polyhedron.reset();
            state.ResumeTiming();
        }
        reportResult(state, result, faces);
    }

    // tree is already fully built by a first check, only the ray queries are timed
    void BM_WarmCheck(benchmark::State &state, const std::string &filePrefix) {
        Polyhedron polyhedron = makePolyhedron(loadMesh(filePrefix, state.range(0)));
        auto result = polyhedron.checkPlaneUnitNormalOrientation();
        for (auto _: state) {
            result = polyhedron.checkPlaneUnitNormalOrientation();
            benchmark::DoNotOptimize(result);
            benchmark::ClobberMemory();
        }
        reportResult(state, result, polyhedron.countFaces());
    }

#ifdef PG_BUNDLED_KDTREE
    // brute force reference, only the bundled version can still switch the tree off
    void BM_NoTreeCheck(benchmark::State &state, const std::string &filePrefix) {
        Polyhedron polyhedron{loadMesh(filePrefix, state.range(0)), 1.0, NormalOrientation::OUTWARDS, PolyhedronIntegrity::DISABLE,
                              MetricUnit::METER, PlaneSelectionAlgorithm::Algorithm::NOTREE};
        std::pair<NormalOrientation, std::set<size_t>> result;
        for (auto _: state) {
            result = polyhedron.checkPlaneUnitNormalOrientation();
            benchmark::DoNotOptimize(result);
            benchmark::ClobberMemory();
        }
        reportResult(state, result, polyhedron.countFaces());
    }
#endif

    // same flags as the kd-tree suite, so the names end in /process_time/real_time there too
    void configure(benchmark::internal::Benchmark *benchmark, const long lastSizeIndex) {
        benchmark->DenseRange(0, lastSizeIndex, 1)->MeasureProcessCPUTime()->UseRealTime();
    }

    void registerBenchmarks() {
        for (const auto &[name, filePrefix]: MESHES) {
            configure(benchmark::RegisterBenchmark(name + "/LazyCheck", BM_LazyCheck, filePrefix), LAST_SIZE_INDEX);
            configure(benchmark::RegisterBenchmark(name + "/WarmCheck", BM_WarmCheck, filePrefix), LAST_SIZE_INDEX);
#ifdef PG_BUNDLED_KDTREE
            configure(benchmark::RegisterBenchmark(name + "/NoTreeCheck", BM_NoTreeCheck, filePrefix), NO_TREE_LAST_SIZE_INDEX);
#endif
        }
    }
}// namespace

int main(int argc, char **argv) {
    registerBenchmarks();
    benchmark::Initialize(&argc, argv);
    if (benchmark::ReportUnrecognizedArguments(argc, argv)) {
        return 1;
    }
    benchmark::AddCustomContext("pg_variant", PG_VARIANT);
    benchmark::RunSpecifiedBenchmarks();
    benchmark::Shutdown();
    return 0;
}
