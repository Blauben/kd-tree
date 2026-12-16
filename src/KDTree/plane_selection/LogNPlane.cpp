#include "KDTree/plane_selection/LogNPlane.h"

namespace kdtree {
    std::tuple<Plane, double, std::variant<ObjectIndexVectors<2>, PlaneEventVectors<2>>> LogNPlane::findPlane(
            const SplitParam &splitParam) {
        //split the geometry through the optimal plane
        const std::function geoSubsetCallback = [](const OptimalPlaneLog &optPlane, const std::shared_ptr<PlaneEventVector> &events, const bool minSideChosen) {
            return generatePlaneEventSubsets(optPlane.splitParam, *events, optPlane.getOptimalPlane(), minSideChosen);
        };
        //init the OptPlane to evaluate generated planes
        //no locking, the sweep below is serial and optPlane is local. the locks were pure overhead and with
        OptimalPlaneLog optPlane{splitParam, geoSubsetCallback, /*useLocking=*/false};
        //generate the PlaneEvents or fetch them if already generated
        std::shared_ptr<PlaneEventVector> events;
        if (const auto *nodeEvents = std::get_if<PlaneEventVector>(&splitParam.boundObjects)) {
            //borrow instead of copying the whole list per node: non owning alias, optPlane (the only other holder)
            //dies at the end of this function and the events are only ever read
            events = std::shared_ptr<PlaneEventVector>(std::shared_ptr<void>{}, const_cast<PlaneEventVector *>(nodeEvents));
        } else {
            events = std::make_shared<PlaneEventVector>(generatePlaneEvents(splitParam));
        }
        ShapeCounter shapeCounter{3, {0, splitParam.objectCount(), 0}};
        traversePlaneEvents(optPlane, events, shapeCounter);
        //generate the shape index lists for the child bounding boxes and return them along with the optimal plane and the plane's cost.
        return {optPlane.getOptimalPlane(), optPlane.getCost(), optPlane.getPointsSplit()};
    }

    PlaneEventVector LogNPlane::generatePlaneEvents(const SplitParam &splitParam) {
        if (std::holds_alternative<ObjectIndexVector>(splitParam.boundObjects)) {
            return generatePlaneEventsFromGeometry(splitParam, {ALL_DIRECTIONS.begin(), ALL_DIRECTIONS.end()});
        }
        return std::get<PlaneEventVector>(splitParam.boundObjects);
    }

    PlaneEventVectors<2> LogNPlane::generatePlaneEventSubsets(const SplitParam &splitParam,
                                                              const PlaneEventVector &planeEvents, const Plane &plane,
                                                              const bool minSide) {
        //flat per-thread lookups indexed by objIndex instead of a hash map + set per node, saves the
        //allocations (which serialize on the heap lock with many threads). grown once, reused across nodes.
        //tasks are tied, so a thread can't switch to another node's task while it uses these.
        thread_local std::vector<Locale> geoClassification;
        //flat per-thread processed indices to avoid duplicates in the geoIndexBoth vector. Otherwise if a shape overlaps both sides of the plane, the shape index would be added multiple times. grown once, reused across nodes.
        thread_local std::vector<char> processedIndices;
        const size_t objectCount = splitParam.geometryObjects.size();
        if (geoClassification.size() < objectCount) {
            geoClassification.resize(objectCount, Locale::BOTH);
            processedIndices.resize(objectCount, 0);
        }
        classifyShapesRelativeToPlane(planeEvents, plane, minSide, geoClassification);
        //per thread scratch for the partition, only lives until the merge below copies it into the real lists.
        //nothing in here recurses into another node, so reusing them is fine
        thread_local PlaneEventVector planeEventsMin{};
        thread_local PlaneEventVector planeEventsMax{};
        planeEventsMin.clear();
        planeEventsMax.clear();
        ObjectIndexVector geoIndexBoth{};
        planeEventsMin.reserve(planeEvents.size() / 2);
        planeEventsMax.reserve(planeEvents.size() / 2);
        //value estimation taken from source paper
        geoIndexBoth.reserve(std::ceil(std::sqrt(planeEvents.size())));

        auto insertToBothIfAbsent = [&geoIndexBoth](const auto geoIndex) {
            if (!processedIndices[geoIndex]) {
                processedIndices[geoIndex] = 1;
                geoIndexBoth.push_back(geoIndex);
            }
        };

        std::ranges::for_each(planeEvents,
                              [&insertToBothIfAbsent](const auto &event) {
                                  switch (geoClassification[event.objIndex]) {
                                      //shape of event only contributes to min side event can be added to side without clipping because no overlap with split plane
                                      case Locale::MIN_ONLY:
                                          planeEventsMin.push_back(event);
                                          break;
                                      //shape of event only contributes to max side event can be added to side without clipping because no overlap with split plane
                                      case Locale::MAX_ONLY:
                                          planeEventsMax.push_back(event);
                                          break;
                                      //shape has area on both sides -> event has to be discarded and scheduled for separate event generation
                                      case Locale::BOTH:
                                      default:
                                          insertToBothIfAbsent(event.objIndex);
                                  }
                              });
        //reset only what we touched, so the next node starts clean
        for (const size_t geoIndex: geoIndexBoth) {
            processedIndices[geoIndex] = 0;
        }

        //generate new plane events for straddling shapes that were discarded previously
        auto [newMinEvents, newMaxEvents] = generatePlaneEventsForClippedShapes(splitParam, geoIndexBoth, plane);
        //merge the new events into the existing sorted lists and return
        PlaneEventVectors<2> result{
                mergePlaneEventLists(planeEventsMin, newMinEvents),
                mergePlaneEventLists(planeEventsMax, newMaxEvents)};
        //don't sit on a top level sized buffer for the rest of the thread's life
        for (PlaneEventVector *scratch: {&planeEventsMin, &planeEventsMax}) {
            if (scratch->capacity() > constants::SCRATCH_EVENT_LIST_MAX_KEEP) {
                PlaneEventVector{}.swap(*scratch);
            }
        }
        return result;
    }

    void LogNPlane::classifyShapesRelativeToPlane(
            const PlaneEventVector &events, const Plane &plane, const bool minSide, std::vector<Locale> &result) {
        //preparing the lookup by initializing all shapes with them having area in both sub bounding boxes.
        //this also overwrites leftovers from previous nodes, so result never needs a reset
        std::ranges::for_each(events, [&result](const auto &event) {
            result[event.objIndex] = Locale::BOTH;
        });
        //now search for conditions proving that the shapes DO NOT have area in both boxes
        std::ranges::for_each(events, [minSide, &result, &plane](const auto &event) {
            if (event.type == PlaneEventType::ending && event.plane.orientation == plane.orientation && event.plane.axisCoordinate <= plane.axisCoordinate) {
                result[event.objIndex] = Locale::MIN_ONLY;
            } else if (event.type == PlaneEventType::starting && event.plane.orientation == plane.orientation && event.plane.axisCoordinate >= plane.axisCoordinate) {
                result[event.objIndex] = Locale::MAX_ONLY;
            } else if (event.type == PlaneEventType::planar && event.plane.orientation == plane.orientation) {
                if (event.plane.axisCoordinate < plane.axisCoordinate || (event.plane.axisCoordinate == plane.axisCoordinate && minSide)) {
                    result[event.objIndex] = Locale::MIN_ONLY;
                }
                if (event.plane.axisCoordinate > plane.axisCoordinate || (event.plane.axisCoordinate == plane.axisCoordinate && !minSide)) {
                    result[event.objIndex] = Locale::MAX_ONLY;
                }
            }
        });
    }

    std::array<PlaneEventVector, 2> LogNPlane::generatePlaneEventsForClippedShapes(
            const SplitParam &splitParam, const ObjectIndexVector &geoIndices, const Plane &plane) {
        auto [minBox, maxBox] = splitParam.boundingBox.splitBox(plane);
        PlaneEventVector minEvents{};
        PlaneEventVector maxEvents{};
        //each shape generates six new PlaneEvents and each shape has area in both boxes
        minEvents.resize(geoIndices.size() * 6);
        maxEvents.resize(geoIndices.size() * 6);

        //lambda for creating PlaneEvents from a vertex triplet (shape) in one of the two sub boxes
        const auto createPlaneEvents = [](const GeometryObject &object, const Box &boundingBox, const size_t geoIndex,
                                          auto destIt) {
            //clip to the voxel and create split plane anchor points using the bounding box
            const auto [minPoint, maxPoint] = boundingBox.clippedBoundingBox(object);
            //associate parameters for PlaneEvent creation
            std::array<std::pair<const Vertex, PlaneEventType>, 2> planeEventParam{
                    std::make_pair(minPoint, PlaneEventType::starting),
                    std::make_pair(maxPoint, PlaneEventType::ending)};
            //create planes in each dimension, be careful to cluster similar anchor points together.
            size_t planeIndex = 0;
            for (const auto &[point, eventType]: planeEventParam) {
                for (const auto &direction: ALL_DIRECTIONS) {
                    //insert directly for parallelization
                    *(destIt + planeIndex++) = PlaneEvent(eventType, Plane(point, direction), geoIndex);
                }
            }
        };

        //transform shapes to vertices
        auto [begin_it, end_it] = transformIterator(geoIndices.cbegin(), geoIndices.cend(), splitParam.geometryObjects);
        std::atomic_long minIndex{0};
        std::atomic_long maxIndex{0};
        //create new events for each shape in both sub boxes
        const auto clipShape = [&minBox, maxBox, &minEvents, &maxEvents, &createPlaneEvents, &minIndex, &maxIndex](
                                       const auto &indexAndObject) {
            const auto &[index, object] = indexAndObject;
            //reserve slots of 6 for the threads using the atomic counters. Size fits because of earlier resize
            createPlaneEvents(*object, minBox, index, minEvents.begin() + minIndex++ * 6);
            createPlaneEvents(*object, maxBox, index, maxEvents.begin() + maxIndex++ * 6);
        };
        //usually only a few shapes straddle, a thread team per node costs way more than that (see the constant)
        if (geoIndices.size() > constants::CLIPPED_EVENTS_PARALLEL_THRESHOLD) {
            thrust::for_each(thrust::device, begin_it, end_it, clipShape);
        } else {
            thrust::for_each(thrust::seq, begin_it, end_it, clipShape);
        }

        //sort the lists for later merge sort integration
        std::sort(minEvents.begin(), minEvents.end());
        std::sort(maxEvents.begin(), maxEvents.end());

        return {minEvents, maxEvents};
    }

    std::unique_ptr<PlaneEventVector> LogNPlane::mergePlaneEventLists(const PlaneEventVector &first,
                                                                      const PlaneEventVector &second) {
        //mergeSort implementation
        auto first_it{first.cbegin()};
        auto second_it{second.cbegin()};
        auto result{std::make_unique<PlaneEventVector>()};
        result->reserve(first.size() + second.size());

        while (first_it != first.cend() || second_it != second.cend()) {
            if (first_it == first.cend() || second_it == second.cend()) {
                result->push_back(first_it == first.cend() ? *second_it++ : *first_it++);
            } else if (*first_it < *second_it) {
                result->push_back(*first_it++);
            } else {
                result->push_back(*second_it++);
            }
        }
        return result;
    }
}// namespace kdtree
