#include "KDTree/plane_selection/NoTreePlane.h"

#include <limits>

namespace kdtree {

    std::tuple<Plane, double, std::variant<ObjectIndexVectors<2>, PlaneEventVectors<2>>> NoTreePlane::findPlane(const SplitParam &splitParam) {
        return {Plane{}, std::numeric_limits<double>::infinity(), ObjectIndexVectors<2>{std::make_unique<ObjectIndexVector>(), std::make_unique<ObjectIndexVector>()}};
    }

}// namespace kdtree
