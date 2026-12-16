#include "KDTree/tree/SplitNode.h"

namespace kdtree {
    SplitNode::SplitNode(SplitParam splitParam, const Plane &plane,
                         std::variant<ObjectIndexVectors<2>, PlaneEventVectors<2>> &shapeIndexLists,
                         const size_t nodeId, const std::array<size_t, 2> childNonReducingChains,
                         const std::array<std::optional<size_t>, 2> childObjectCounts)
        : TreeNode(std::move(splitParam), nodeId, false), _plane{plane}, _boundingBox{_splitParam->boundingBox},
          _shapeLists{std::move(shapeIndexLists)}, _childNonReducingChains{childNonReducingChains},
          _childObjectCounts{childObjectCounts} {
        LOG_DEBUG("SplitNode: Constructed with nodeId " + std::to_string(nodeId));
    }

    std::shared_ptr<TreeNode> SplitNode::getChildNode(const size_t index) {
        LOG_DEBUG("SplitNode: getChildNode(", std::to_string(index), ") called for nodeId ", std::to_string(this->nodeId));
        //create a reference to store the built node in
        std::shared_ptr<TreeNode> &node = index == 0 ? _lesser : _greater;
        //node is not yet built
        _childNodeCreated[index].call([this, &node, &index] {
            LOG_DEBUG("SplitNode: Building child " + std::string(index == 0 ? "min" : "max") + " node for nodeId " + std::to_string(this->nodeId));
            const SplitParam &parent{*_splitParam};
            //get the bounding box after splitting;
            auto [lesserBox, greaterBox] = this->_boundingBox.splitBox(this->_plane);
            //get the shapes of the box. move the list itself, the parent's own list isn't copied either
            //(a plain copy of the parent param used to drag the whole parent list along, just to overwrite it)
            auto childObjects = std::visit([index](auto &typeLists) -> std::variant<ObjectIndexVector, PlaneEventVector> {
                return std::move(*typeLists[index]);
            },
                                           _shapeLists);
            const auto childDirection = static_cast<Direction>((static_cast<int>(parent.splitDirection) + 1) % constants::DIMENSIONS);
            SplitParam childParam{parent.geometryObjects, std::move(childObjects), index == 0 ? lesserBox : greaterBox,
                                  childDirection, parent.planeSelectionStrategy, parent.nodeRegister, parent.particleMode};
            //increase the recursion depth of the direct child by 1
            childParam.depth = this->depth + 1;
            //run of splits that didn't reduce this child's shapes, decided by the factory when it made this split
            childParam.nonReducingSplitChain = _childNonReducingChains[index];
            //already counted by the factory when it made this split
            childParam.knownObjectCount = _childObjectCounts[index];
            node = TreeNodeFactory::createTreeNode(std::move(childParam));
            _childIsEmptyLeaf[index] = node->isLeaf() && static_cast<const LeafNode &>(*node).isEmpty();
            //publish for getChildNodeRaw, node is never reassigned after this
            _childCache[index].store(node.get(), std::memory_order_release);
            //whichever call is the second to finish is guaranteed (via the atomic's acquire-release ordering) to see
            //the other call's writes, so it can safely free the now-unneeded splitParam exactly once.
            if (_builtChildCount.fetch_add(1, std::memory_order_acq_rel) == 1) {
                _splitParam.reset();
            }
        });
        return node;
    }

    TreeNode *SplitNode::getChildNodeRaw(const size_t index) {
        if (TreeNode *cached = _childCache[index].load(std::memory_order_acquire)) {
            return cached;
        }
        return getChildNode(index).get();
    }

    bool SplitNode::childIsEmptyLeaf(const size_t index) const {
        return _childIsEmptyLeaf[index];
    }

    std::vector<std::shared_ptr<TreeNode>> SplitNode::getChildrenForIntersection(
            const Vertex &origin, const Vertex &ray, const Vertex &inverseRay) {
        LOG_DEBUG("SplitNode: getChildrenForIntersection called for nodeId ", std::to_string(this->nodeId));
        std::array<size_t, 2> childIndices{};
        const size_t count = childIndicesForIntersection(origin, ray, inverseRay, childIndices);
        std::vector<std::shared_ptr<TreeNode>> delegates{};
        delegates.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            delegates.push_back(getChildNode(childIndices[i]));
        }
        return delegates;
    }

    size_t SplitNode::childIndicesForIntersection(const Vertex &origin, const Vertex &ray, const Vertex &inverseRay,
                                                  std::array<size_t, 2> &childIndices) const {
        //calculate entry and exit points of the ray hitting the bounding box
        const auto [t_enter, t_exit] = _boundingBox.rayBoxIntersection(origin, inverseRay);
        return childIndicesForInterval(origin, ray, t_enter, t_exit, _plane.rayPlaneIntersection(origin, inverseRay), childIndices);
    }

    size_t SplitNode::childIndicesForIntersection(const Vertex &origin, const Vertex &ray, const Vertex &inverseRay,
                                                  Box::RaySlabs &slabs, std::array<size_t, 2> &childIndices,
                                                  Box::RaySlabs &secondSlabs) const {
        //same numbers rayBoxIntersection would compute on this box, just without redoing the 6 faces
        const auto [t_enter, t_exit] = Box::rayEnterExit(slabs, inverseRay);
        const double t_split{_plane.rayPlaneIntersection(origin, inverseRay)};
        const size_t count = childIndicesForInterval(origin, ray, t_enter, t_exit, t_split, childIndices);
        //the child boxes only differ from this one in the face on the split plane, whose crossing is t_split
        const auto axis = static_cast<size_t>(_plane.orientation);
        //second one first, it still needs this box's crossings
        if (count == 2) {
            secondSlabs = slabs;
            (childIndices[1] == 0 ? secondSlabs.tMax : secondSlabs.tMin)[axis] = t_split;
        }
        if (count > 0) {
            (childIndices[0] == 0 ? slabs.tMax : slabs.tMin)[axis] = t_split;
        }
        return count;
    }

    Box::RaySlabs SplitNode::raySlabs(const Vertex &origin, const Vertex &inverseRay) const {
        return _boundingBox.raySlabs(origin, inverseRay);
    }

    size_t SplitNode::childIndicesForInterval(const Vertex &origin, const Vertex &ray, const double t_enter,
                                              const double t_exit, const double t_split,
                                              std::array<size_t, 2> &childIndices) const {
        // bounding box was not hit because the ray passed the box or is moving into the opposite direction of it. Tolerance is used to avoid numerical issues when the ray is very close to the box but not hitting it. Negliecting the tolerance would lead to a situation where the ray is very close to the box but not hitting it, which would result in an empty intersection set. This is not desired behavior, as it would lead to missing potential intersections with shapes contained in the box.
        if (t_exit < t_enter - constants::EPSILON_NUMERICAL_TOLERANCE || t_exit < 0) {
            LOG_DEBUG("SplitNode: Ray missed bounding box for nodeId ", std::to_string(this->nodeId));
            return 0;
        }
        //the split plane is hit inside of the bounding box -> both child boxes need to be checked
        const bool isParallel = std::isinf(t_split);
        const bool planeIsHitInsideBox = 0 <= t_split && t_enter - constants::EPSILON_NUMERICAL_TOLERANCE <= t_split && t_split <= t_exit + constants::EPSILON_NUMERICAL_TOLERANCE;
        if (!isParallel && planeIsHitInsideBox) {
            LOG_DEBUG("SplitNode: Plane hit inside bounding box for nodeId ", std::to_string(this->nodeId));
            childIndices = {0, 1};
            return 2;
        }
        // index 0 is the lesser child, index 1 the greater one, so originIsBigger
        // maps directly to the child index without needing to invert it.
        const bool originIsBigger = origin[static_cast<int>(_plane.orientation)] >= _plane.axisCoordinate;
        // The ray never reaches the split plane - either it is parallel to it (t_split is +-inf, isParallel) or the plane lies behind the ray's origin (t_split < 0). Take the box closer to the origin
        if (isParallel || t_split < 0) {
            LOG_DEBUG("SplitNode: Ray parallel to or split plane behind ray origin for nodeId ", std::to_string(this->nodeId));
            childIndices[0] = static_cast<size_t>(originIsBigger);
            return 1;
        }
        // At this point only one box is hit and the split plane is crossed by the ray somewhere in this space: either the one entered before the split plane is
        // reached (t_split > t_exit) or the one entered after (t_split < t_enter). Normally boxOnOriginSide in combination with originIsBigger would be enough to determine which box is hit. However the origin could lie on the split plane which would make the determination ambiguous.
        // Check if the origin lies on the split plane and if so, return the box that is hit by the ray. The box that is hit by the ray is determined by the direction of the ray and the position of the box relative to the origin.
        if (std::abs(origin[static_cast<int>(_plane.orientation)] - _plane.axisCoordinate) < constants::EPSILON_NUMERICAL_TOLERANCE) {
            LOG_DEBUG("SplitNode: Ray origin lies on split plane for nodeId ", std::to_string(this->nodeId));
            // if the ray is increasing on the axis of the split plane, the box that is hit is the one that is greater than the split plane -> index 1.
            childIndices[0] = static_cast<size_t>(ray[static_cast<int>(_plane.orientation)] > 0);
            return 1;
        }
        const bool boxOnOriginSide = t_split > t_exit;
        const bool boxIsGreater = boxOnOriginSide ? originIsBigger : !originIsBigger;
        childIndices[0] = static_cast<size_t>(boxIsGreater);
        LOG_DEBUG("SplitNode: Ray hits ", childIndices[0] == 0 ? "lesser" : "greater", " box for nodeId ", std::to_string(this->nodeId));
        return 1;
    }

    std::string SplitNode::toString() const {
        std::stringstream sstream{};
        sstream << "SplitNode ID:  " << this->nodeId << ", Depth: " << this->depth << ", Plane: " << this->_plane << std::endl;
        sstream << "Children; Lesser: " << (this->_lesser != nullptr ? std::to_string(this->_lesser->nodeId) : "None")
                << "; Greater: " << (this->_greater != nullptr ? std::to_string(this->_greater->nodeId) : "None") << std::endl;
        if (this->_lesser != nullptr) {
            sstream << *this->_lesser;
        }
        if (this->_greater != nullptr) {
            sstream << *this->_greater;
        }
        return sstream.str();
    }

    std::ostream &operator<<(std::ostream &os, const SplitNode &node) {
        std::cout << node.toString();

        return os;
    }
}// namespace kdtree
