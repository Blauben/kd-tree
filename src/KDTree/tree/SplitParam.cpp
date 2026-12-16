#include "KDTree/tree/SplitParam.h"

#include <numeric>

namespace kdtree {

    size_t SplitParam::objectCount() const {
        return knownObjectCount ? *knownObjectCount : countGeometryObjects(boundObjects);
    }

    SplitParam::SplitParam(const std::vector<GeometryObject> &geometryObjects, const Box &boundingBox,
                           const Direction splitDirection,
                           const std::shared_ptr<PlaneSelectionAlgorithm> &planeSelectionStrategy, NodeRegister &nodeRegister, const bool particleMode)
        : geometryObjects{geometryObjects}, boundObjects{ObjectIndexVector(geometryObjects.size())}, boundingBox{boundingBox},
          splitDirection{splitDirection}, planeSelectionStrategy{planeSelectionStrategy}, nodeRegister{nodeRegister}, particleMode{particleMode} {
        auto &indexList = std::get<ObjectIndexVector>(boundObjects);
        std::iota(indexList.begin(), indexList.end(), 0);
    }

    SplitParam::SplitParam(const std::vector<GeometryObject> &geometryObjects,
                           std::variant<ObjectIndexVector, PlaneEventVector> boundObjects, const Box &boundingBox,
                           const Direction splitDirection,
                           const std::shared_ptr<PlaneSelectionAlgorithm> &planeSelectionStrategy, NodeRegister &nodeRegister, const bool particleMode)
        : geometryObjects{geometryObjects}, boundObjects{std::move(boundObjects)}, boundingBox{boundingBox},
          splitDirection{splitDirection}, planeSelectionStrategy{planeSelectionStrategy}, nodeRegister{nodeRegister}, particleMode{particleMode} {
    }

}// namespace kdtree
