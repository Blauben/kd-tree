// kd-tree vs. CGAL's AABB tree, ray shooting against the scaled benchmark meshes.
// Same rays as KDTree_time: one ray per face, from the origin through the face centroid.
// Both sides dedupe hit points per ray in a std::set, like KDTree::getIntersections does,
// so the "intersections" counter should (mostly, float noise aside) match between them.
#include "KDTree/input/TetgenAdapter.h"
#include "KDTree/tree/KDTree.h"
#include "KDTree/tree/KdDefinitions.h"

#include <CGAL/AABB_traits_3.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_triangle_primitive_3.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Simple_cartesian.h>
#include <CGAL/version.h>

#include <benchmark/benchmark.h>

#include <array>
#include <filesystem>
#include <memory>
#include <set>
#include <string>
#include <variant>
#include <vector>

namespace {
    using kdtree::IndexVector;
    using kdtree::Vertex;

    // injected by CMake from cmake/scale_test_meshes.cmake, so it stays in sync with KDTree_time
    constexpr std::array MESH_SIZES{CGAL_CMP_MESH_SIZES};

    struct MeshInfo {
        std::string displayName;// same names as in kd_time_main.cpp
        std::string basename;
        bool nodeFace;// .node/.face pair instead of .ply
    };

    const std::vector<MeshInfo> MESHES{
            {"ErosPolyhedron", "Eros", true},
            {"SpherePolyhedron", "sphere", true},
            {"A8567Mesh", "a8567.tab", false},
            {"67PESANAVCAMMesh", "67P_ESA_NAVCAM_Jul2015data_256k", false},
            {"ToutatisMesh", "4179toutatis.tab", false},
            {"ItokawaObjectMesh", "Object_25143_Itokawa_200k", false},
            {"Hartley2Mesh", "hartley2_2012_cart", false},
            {"ShapeSFMMesh", "SHAPE_SFM_3M_v20180804", false},
            {"MU69Mesh", "MU69_Merged", false},
    };

    std::vector<std::string> meshFiles(const MeshInfo &mesh, const size_t sizeIndex) {
        const std::string base = std::string{CGAL_CMP_MESH_DIR} + "/" + mesh.basename + "_scaled-" + std::to_string(MESH_SIZES.at(sizeIndex));
        if (mesh.nodeFace) {
            return {base + ".node", base + ".face"};
        }
        return {base + ".ply"};
    }

    struct MeshData {
        std::vector<Vertex> vertices;
        std::vector<IndexVector> faces;
        // ray directions, centroid / 10 like KDTree_time (scale doesn't matter, it's a ray)
        std::vector<Vertex> directions;
    };

    // registration order is mesh -> size -> impl, so keeping just the last mesh around never reloads
    std::shared_ptr<const MeshData> loadMesh(const MeshInfo &mesh, const size_t sizeIndex) {
        static std::string cachedKey;
        static std::shared_ptr<const MeshData> cached;
        const std::string key = mesh.basename + "/" + std::to_string(sizeIndex);
        if (key == cachedKey) {
            return cached;
        }
        cached.reset();// free the old one before loading the next, the big ones aren't small
        auto [vertices, faces] = kdtree::TetgenAdapter{meshFiles(mesh, sizeIndex)}.getPolyhedralSource();
        auto data = std::make_shared<MeshData>();
        data->directions.reserve(faces.size());
        for (const auto &face: faces) {
            Vertex c{0, 0, 0};
            for (const size_t v: face) {
                for (int i = 0; i < 3; ++i) c[i] += vertices[v][i];
            }
            data->directions.push_back({c[0] / 30., c[1] / 30., c[2] / 30.});
        }
        data->vertices = std::move(vertices);
        data->faces = std::move(faces);
        cachedKey = key;
        cached = std::move(data);
        return cached;
    }

    // false + skip message if the scaled mesh isn't there (e.g. mesh dir from an older build)
    bool meshAvailable(benchmark::State &state, const MeshInfo &mesh, const size_t sizeIndex) {
        for (const auto &file: meshFiles(mesh, sizeIndex)) {
            if (!std::filesystem::exists(file)) {
                state.SkipWithError("missing mesh file " + file);
                return false;
            }
        }
        return true;
    }

    void report(benchmark::State &state, const MeshData &mesh, const size_t intersections) {
        state.counters["faces"] = static_cast<double>(mesh.faces.size());
        state.counters["intersections"] = static_cast<double>(intersections);
        state.SetComplexityN(static_cast<benchmark::ComplexityN>(mesh.faces.size()));
    }

    /////////////
    // kd-tree //
    /////////////
    constexpr Vertex ORIGIN{0, 0, 0};

    size_t kdQueryAll(kdtree::KDTree &tree, const MeshData &mesh) {
        std::set<Vertex> hits;
        size_t total = 0;
        for (const auto &dir: mesh.directions) {
            hits.clear();
            tree.getIntersections(ORIGIN, dir, hits);
            total += hits.size();
        }
        return total;
    }

    // lazy build driven by the queries, same as KDTree_time's <Mesh>/Log
    void BM_KDTree_BuildAndQuery(benchmark::State &state, const MeshInfo &info, const size_t sizeIndex) {
        if (!meshAvailable(state, info, sizeIndex)) return;
        const auto mesh = loadMesh(info, sizeIndex);
        size_t intersections = 0;
        for (auto _: state) {
            kdtree::KDTree tree{mesh->vertices, mesh->faces, kdtree::PlaneSelectionAlgorithm::Algorithm::LOG};
            intersections = kdQueryAll(tree, *mesh);
            benchmark::DoNotOptimize(intersections);
        }
        report(state, *mesh, intersections);
    }

    void BM_KDTree_Build(benchmark::State &state, const MeshInfo &info, const size_t sizeIndex) {
        if (!meshAvailable(state, info, sizeIndex)) return;
        const auto mesh = loadMesh(info, sizeIndex);
        for (auto _: state) {
            kdtree::KDTree tree{mesh->vertices, mesh->faces, kdtree::PlaneSelectionAlgorithm::Algorithm::LOG};
            tree.prebuildTree();
            benchmark::ClobberMemory();
        }
        report(state, *mesh, 0);
    }

    void BM_KDTree_Query(benchmark::State &state, const MeshInfo &info, const size_t sizeIndex) {
        if (!meshAvailable(state, info, sizeIndex)) return;
        const auto mesh = loadMesh(info, sizeIndex);
        kdtree::KDTree tree{mesh->vertices, mesh->faces, kdtree::PlaneSelectionAlgorithm::Algorithm::LOG};
        tree.prebuildTree();
        size_t intersections = 0;
        for (auto _: state) {
            intersections = kdQueryAll(tree, *mesh);
            benchmark::DoNotOptimize(intersections);
        }
        report(state, *mesh, intersections);
    }

    //////////
    // CGAL //
    //////////
    template<class K>
    struct Cgal {
        using Point = typename K::Point_3;
        using Triangle = typename K::Triangle_3;
        using Ray = typename K::Ray_3;
        using Primitive = CGAL::AABB_triangle_primitive_3<K, typename std::vector<Triangle>::const_iterator>;
        using Tree = CGAL::AABB_tree<CGAL::AABB_traits_3<K, Primitive>>;
        using Hit = typename Tree::template Intersection_and_primitive_id<Ray>::Type;

        // converted once outside the timing, the kd-tree gets its vector<Vertex> for free as well
        struct Input {
            std::vector<Point> points;
            std::vector<Ray> rays;
        };

        static Input convert(const MeshData &mesh) {
            Input in;
            in.points.reserve(mesh.vertices.size());
            for (const auto &v: mesh.vertices) in.points.emplace_back(v[0], v[1], v[2]);
            in.rays.reserve(mesh.directions.size());
            const Point origin{0, 0, 0};
            for (const auto &d: mesh.directions) in.rays.emplace_back(origin, typename K::Vector_3{d[0], d[1], d[2]});
            return in;
        }

        // triangle soup from the indices is part of the build, the kd-tree does that too
        static std::vector<Triangle> triangles(const MeshData &mesh, const Input &in) {
            std::vector<Triangle> tris;
            tris.reserve(mesh.faces.size());
            for (const auto &f: mesh.faces) tris.emplace_back(in.points[f[0]], in.points[f[1]], in.points[f[2]]);
            return tris;
        }

        static size_t queryAll(const Tree &tree, const Input &in) {
            std::vector<Hit> hits;
            std::set<Point> unique;
            size_t total = 0;
            for (const auto &ray: in.rays) {
                hits.clear();
                unique.clear();
                tree.all_intersections(ray, std::back_inserter(hits));
                // ray lying in a triangle gives a segment, the kd-tree skips those (parallel case) so do we
                for (const auto &hit: hits) {
                    if (const Point *p = std::get_if<Point>(&hit.first)) unique.insert(*p);
                }
                total += unique.size();
            }
            return total;
        }

        // AABB_tree builds lazily on the first query too, so this is the fair twin of the kd-tree one
        static void BM_BuildAndQuery(benchmark::State &state, const MeshInfo &info, const size_t sizeIndex) {
            if (!meshAvailable(state, info, sizeIndex)) return;
            const auto mesh = loadMesh(info, sizeIndex);
            const Input in = convert(*mesh);
            size_t intersections = 0;
            for (auto _: state) {
                const auto tris = triangles(*mesh, in);
                Tree tree{tris.cbegin(), tris.cend()};
                intersections = queryAll(tree, in);
                benchmark::DoNotOptimize(intersections);
            }
            report(state, *mesh, intersections);
        }

        static void BM_Build(benchmark::State &state, const MeshInfo &info, const size_t sizeIndex) {
            if (!meshAvailable(state, info, sizeIndex)) return;
            const auto mesh = loadMesh(info, sizeIndex);
            const Input in = convert(*mesh);
            for (auto _: state) {
                const auto tris = triangles(*mesh, in);
                Tree tree{tris.cbegin(), tris.cend()};
                tree.build();
                benchmark::ClobberMemory();
            }
            report(state, *mesh, 0);
        }

        static void BM_Query(benchmark::State &state, const MeshInfo &info, const size_t sizeIndex) {
            if (!meshAvailable(state, info, sizeIndex)) return;
            const auto mesh = loadMesh(info, sizeIndex);
            const Input in = convert(*mesh);
            const auto tris = triangles(*mesh, in);
            Tree tree{tris.cbegin(), tris.cend()};
            tree.build();
            size_t intersections = 0;
            for (auto _: state) {
                intersections = queryAll(tree, in);
                benchmark::DoNotOptimize(intersections);
            }
            report(state, *mesh, intersections);
        }
    };

    // plain doubles like the kd-tree vs. CGAL's usual robust-predicates kernel
    using CgalSC = Cgal<CGAL::Simple_cartesian<double>>;
    using CgalEpick = Cgal<CGAL::Exact_predicates_inexact_constructions_kernel>;

    using BenchFn = void (*)(benchmark::State &, const MeshInfo &, size_t);

    // impl name, phase name, function
    struct Variant {
        const char *impl;
        const char *phase;
        BenchFn fn;
    };

    const std::array VARIANTS{
            Variant{"KDTree", "BuildAndQuery", BM_KDTree_BuildAndQuery},
            Variant{"KDTree", "Build", BM_KDTree_Build},
            Variant{"KDTree", "Query", BM_KDTree_Query},
            Variant{"CGAL_SC", "BuildAndQuery", CgalSC::BM_BuildAndQuery},
            Variant{"CGAL_SC", "Build", CgalSC::BM_Build},
            Variant{"CGAL_SC", "Query", CgalSC::BM_Query},
            Variant{"CGAL_Epick", "BuildAndQuery", CgalEpick::BM_BuildAndQuery},
            Variant{"CGAL_Epick", "Build", CgalEpick::BM_Build},
            Variant{"CGAL_Epick", "Query", CgalEpick::BM_Query},
    };

    // mesh -> size -> variant order on purpose, see loadMesh. names: <Mesh>/<Impl>/<Phase>/<sizeIndex>
    void registerBenchmarks() {
        for (const auto &mesh: MESHES) {
            for (size_t size = 0; size < MESH_SIZES.size(); ++size) {
                for (const auto &v: VARIANTS) {
                    // UseRealTime + process cpu time: the OMP kd-tree build runs off the main thread
                    benchmark::RegisterBenchmark(mesh.displayName + "/" + v.impl + "/" + v.phase,
                                                 [&mesh, size, fn = v.fn](benchmark::State &state) { fn(state, mesh, size); })
                            ->Arg(static_cast<int64_t>(size))
                            ->MeasureProcessCPUTime()
                            ->UseRealTime()
                            ->Unit(benchmark::kMillisecond);
                }
            }
        }
    }
}// namespace

int main(int argc, char **argv) {
    registerBenchmarks();
    benchmark::Initialize(&argc, argv);
    if (benchmark::ReportUnrecognizedArguments(argc, argv)) {
        return 1;
    }
    benchmark::AddCustomContext("cgal_version", CGAL_VERSION_STR);
    benchmark::AddCustomContext("kd_tree_parallelization", CGAL_CMP_KD_TREE_PARALLELIZATION);
    benchmark::AddCustomContext("mesh_dir", CGAL_CMP_MESH_DIR);
    benchmark::RunSpecifiedBenchmarks();
    benchmark::Shutdown();
    return 0;
}
