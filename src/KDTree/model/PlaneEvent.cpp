#include "KDTree/model/PlaneEvent.h"

namespace kdtree {
    namespace {
        //calls fn once per distinct objIndex, in first-seen order. flat per-thread marks instead of a fresh
        //hash set per call (this runs ~3x per node while building), grown once and reset after use
        template<typename Fn>
        void forEachDistinctObject(const PlaneEventVector &eventList, Fn &&fn) {
            thread_local std::vector<char> seen;
            for (const auto &event: eventList) {
                if (event.objIndex >= seen.size()) {
                    seen.resize(std::max<size_t>(event.objIndex + 1, 2 * seen.size()), 0);
                }
                if (!seen[event.objIndex]) {
                    seen[event.objIndex] = 1;
                    fn(static_cast<size_t>(event.objIndex));
                }
            }
            //reset only what we touched
            for (const auto &event: eventList) {
                seen[event.objIndex] = 0;
            }
        }
    }// namespace

    PlaneEvent::PlaneEvent(const PlaneEventType type, const Plane plane, const unsigned objIndex)
        : plane{plane}, objIndex{objIndex}, type{type} {
    }

    bool PlaneEvent::operator<(const PlaneEvent &other) const {
        if (this->plane.axisCoordinate != other.plane.axisCoordinate) {
            return this->plane.axisCoordinate < other.plane.axisCoordinate;
        }
        if (this->plane.orientation == other.plane.orientation) {
            return this->type < other.type;
        }
        return static_cast<unsigned>(this->plane.orientation) < static_cast<unsigned>(other.plane.orientation);
    }

    bool PlaneEvent::operator==(const PlaneEvent &other) const {
        return type == other.type && plane == other.plane && objIndex == other.objIndex;
    }

    ObjectIndexVector convertEventsToGeometry(const std::variant<ObjectIndexVector, PlaneEventVector> &events) {
        if (std::holds_alternative<ObjectIndexVector>(events)) {
            return std::get<ObjectIndexVector>(events);
        }
        const auto &eventList{std::get<PlaneEventVector>(events)};
        ObjectIndexVector shapes{};
        shapes.reserve(eventList.size());
        //used to avoid duplication, keeps first-seen order
        forEachDistinctObject(eventList, [&shapes](const size_t geometryIndex) {
            shapes.push_back(geometryIndex);
        });
        shapes.shrink_to_fit();
        return shapes;
    }

    size_t countGeometryObjects(const std::variant<ObjectIndexVector, PlaneEventVector> &geometry) {
        return std::visit(util::overloaded{
                                  [](const ObjectIndexVector &indexList) {
                                      return indexList.size();
                                  },
                                  [](const PlaneEventVector &eventList) -> size_t {
                                      if (eventList.empty()) {
                                          return 0;
                                      }
                                      //every shape has exactly one starting or planar event per direction its events
                                      //were made for, so counting those of one direction counts the shapes. no dedupe needed
                                      const Direction direction = eventList.front().plane.orientation;
                                      return static_cast<size_t>(std::ranges::count_if(eventList, [direction](const PlaneEvent &event) {
                                          return event.plane.orientation == direction && event.type != PlaneEventType::ending;
                                      }));
                                  }},
                          geometry);
    }
}// namespace kdtree
