#include "KDTree/plane_selection/PlaneEventAlgorithm.h"
#include "KDTree/util/UtilityContainer.h"

namespace kdtree {
    ShapeCounter::ShapeCounter(const size_t dimensionCount, const std::array<size_t, 3> &initialValues)
        : _dimensionShapeValues(dimensionCount, initialValues) {
        if (dimensionCount == 0) {
            throw std::invalid_argument("Dimension count must be greater than zero");
        }
    }

    void ShapeCounter::updateMax(Direction direction, const size_t p_planar, const size_t p_end) {
        _dimensionShapeValues.at(static_cast<size_t>(direction) % _dimensionShapeValues.size()).at(1) -= p_planar +
                                                                                                         p_end;
    }

    void ShapeCounter::updateMin(Direction direction, const size_t p_planar, const size_t p_start) {
        _dimensionShapeValues.at(static_cast<size_t>(direction) % _dimensionShapeValues.size()).at(0) += p_planar +
                                                                                                         p_start;
    }

    void ShapeCounter::setPlanar(Direction direction, const size_t p_planar) {
        _dimensionShapeValues.at(static_cast<size_t>(direction) % _dimensionShapeValues.size()).at(2) = p_planar;
    }

    size_t ShapeCounter::getMin(Direction direction) const {
        return _dimensionShapeValues.at(static_cast<size_t>(direction) % _dimensionShapeValues.size()).at(0);
    }

    size_t ShapeCounter::getMax(Direction direction) const {
        return _dimensionShapeValues.at(static_cast<size_t>(direction) % _dimensionShapeValues.size()).at(1);
    }

    size_t ShapeCounter::getPlanar(Direction direction) const {
        return _dimensionShapeValues.at(static_cast<size_t>(direction) % _dimensionShapeValues.size()).at(2);
    }

    PlaneEventVector PlaneEventAlgorithm::generatePlaneEventsFromGeometry(const SplitParam &splitParam,
                                                                          std::vector<Direction> directions) {
        if (std::holds_alternative<PlaneEventVector>(splitParam.boundObjects)) {
            return std::get<PlaneEventVector>(splitParam.boundObjects);
        }
        const auto &boundShapes{std::get<ObjectIndexVector>(splitParam.boundObjects)};
        //transform the shapes into vertices
        auto [vertex_begin, vertex_end] = transformIterator(boundShapes.cbegin(), boundShapes.cend(),
                                                            splitParam.geometryObjects);

        // Store the clipped results in a struct to avoid multiple passes over the data
        struct ClipResult {
            Vertex minPoint;
            Vertex maxPoint;
            size_t objIndex;
            std::array<bool, 3> isPlanarInDirection;
        };

        const bool parallel = boundShapes.size() > constants::EVENT_GENERATION_PARALLEL_THRESHOLD;

        // Generate clipped results for each shape
        thrust::host_vector<ClipResult> clippedResults(boundShapes.size());
        const auto clipShape = [&splitParam, &directions](const auto &indexAndVertices) {
            const auto [index, vertices] = indexAndVertices;
            const auto clippedVertices = splitParam.boundingBox.clipToVoxel(vertices);
            const auto [minPoint, maxPoint] = Box::getBoundingBox<std::vector<Vertex>>(clippedVertices);
            std::array<bool, 3> isPlanarInDirection{};
            for (const auto direction: directions) {
                isPlanarInDirection[static_cast<size_t>(direction)] = minPoint[static_cast<size_t>(direction)] == maxPoint[static_cast<size_t>(direction)];
            }
            return ClipResult{minPoint, maxPoint, index, isPlanarInDirection};
        };
        //thrust::seq, not thrust::host: host can be configured to OMP/TBB and then isn't serial at all
        if (parallel) {
            thrust::transform(thrust::device, vertex_begin, vertex_end, clippedResults.begin(), clipShape);
        } else {
            thrust::transform(thrust::seq, vertex_begin, vertex_end, clippedResults.begin(), clipShape);
        }

        // Generate plane events from the clipped results: one block per shape, in shape order, inside a block
        // per direction one planar event or a starting + ending pair.
        // 1. block starts: every shape knows its event count, so a plain prefix sum over the shapes does it. Afterwards, every shape knows where to write its events in the output vector.
        std::vector<size_t> offsets(boundShapes.size() + 1, 0);
        for (size_t shape = 0; shape < boundShapes.size(); ++shape) {
            size_t count = 0;
            for (const auto dir: directions) {
                count += clippedResults[shape].isPlanarInDirection[static_cast<size_t>(dir)] ? 1 : 2;
            }
            offsets[shape + 1] = offsets[shape] + count;
        }

        // 2. every shape writes its own block, no overlap, so this parallelizes freely
        std::vector<PlaneEvent> output(offsets.back());
        const auto writeEvents = [&clippedResults, &offsets, &output, &directions](const size_t shape) {
            const ClipResult &src = clippedResults[shape];
            auto out = output.begin() + static_cast<std::ptrdiff_t>(offsets[shape]);
            for (const auto dir: directions) {
                if (src.isPlanarInDirection[static_cast<size_t>(dir)]) {
                    *out++ = PlaneEvent(PlaneEventType::planar, Plane(src.minPoint, dir), src.objIndex);
                } else {
                    *out++ = PlaneEvent(PlaneEventType::starting, Plane(src.minPoint, dir), src.objIndex);
                    *out++ = PlaneEvent(PlaneEventType::ending, Plane(src.maxPoint, dir), src.objIndex);
                }
            }
        };
        const thrust::counting_iterator<size_t> firstShape(0);
        const thrust::counting_iterator<size_t> lastShape(boundShapes.size());
        if (parallel) {
            thrust::for_each(thrust::device, firstShape, lastShape, writeEvents);
        } else {
            thrust::for_each(thrust::seq, firstShape, lastShape, writeEvents);
        }

        //the root sort is the one big serial chunk in the Log build. task based, so it also helps
        //inside the build tasks by feeding idle threads of the existing team
        util::parallelSort(output.begin(), output.end());
        return output;
    }

}// namespace kdtree
