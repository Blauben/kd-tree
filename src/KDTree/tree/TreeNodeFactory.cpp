#include "KDTree/tree/TreeNodeFactory.h"
#include "KDTree/tree/NodeRegister.h"

namespace kdtree::TreeNodeFactory {
    namespace {
        std::shared_ptr<TreeNode> createLeafNode(SplitParam &&splitParam, const size_t nodeId) {
            NodeRegister &nodeRegister = splitParam.nodeRegister;
            auto leafNode = std::make_shared<LeafNode>(std::move(splitParam), nodeId);
            nodeRegister.registerLeafNode(leafNode);
            return leafNode;
        }
    }// namespace

    std::shared_ptr<TreeNode> createTreeNode(const SplitParam &splitParam) {
        return createTreeNode(SplitParam{splitParam});
    }

    std::shared_ptr<TreeNode> createTreeNode(SplitParam &&splitParam) {
        //plain counter per tree, no more 2 * id + 1 overflow at depth 64
        const size_t nodeId = splitParam.nodeRegister.nextNodeId();
        LOG_DEBUG("TreeNodeFactory: createTreeNode called for nodeId ", std::to_string(nodeId));
        //avoid splitting after certain tree depth
        if (splitParam.depth >= constants::MAX_RECURSION_DEPTH) {
            LOG_WARN("TreeNodeFactory: Max recursion depth reached, creating LeafNode for nodeId " + std::to_string(nodeId));
            return createLeafNode(std::move(splitParam), nodeId);
        }
        //the last splits on this path only shrank the box around the same shapes, more of them won't help either
        if (splitParam.nonReducingSplitChain >= constants::MAX_CONSECUTIVE_NON_REDUCING_SPLITS) {
            LOG_DEBUG("TreeNodeFactory: Creating LeafNode for nodeId " + std::to_string(nodeId) + ", too many splits in a row without reducing the shapes");
            return createLeafNode(std::move(splitParam), nodeId);
        }
        //counted once here (or handed down by the parent), findPlane reuses it
        const size_t numberOfObjects{splitParam.objectCount()};
        splitParam.knownObjectCount = numberOfObjects;
        //find optimal plane splitting this node's bounding box
        auto [plane, planeCost, shapeLists] = splitParam.planeSelectionStrategy->findPlane(splitParam);
        const double costWithoutSplit = static_cast<double>(numberOfObjects) * constants::SHAPE_INTERSECTION_COST;

        //infinite cost means the plane lies on the box boundary (or none was found), so the split can't shrink anything.
        //the child lists aren't filled then, so don't count them
        if (std::isinf(planeCost) || planeCost > costWithoutSplit) {
            LOG_DEBUG("TreeNodeFactory: Creating LeafNode for nodeId " + std::to_string(nodeId) + ", planeCost: " + std::to_string(planeCost) + ", costWithoutSplit: " + std::to_string(costWithoutSplit));
            return createLeafNode(std::move(splitParam), nodeId);
        }
        const auto [geometryInMinimalBox, geometryInMaximalBox] = std::visit([](auto &typeLists) {
            return std::array{countGeometryObjects(*typeLists[0]), countGeometryObjects(*typeLists[1])};
        },
                                                                             shapeLists);
        //if the split doesn't reduce the number of shapes in either child, it is an empty cut. If this happens in a particle tree, we can't split further.
        const bool emptyCut = numberOfObjects <= geometryInMinimalBox + geometryInMaximalBox && (geometryInMinimalBox == 0 || geometryInMaximalBox == 0);
        if (emptyCut && splitParam.particleMode) {
            LOG_DEBUG("TreeNodeFactory: Creating LeafNode for nodeId " + std::to_string(nodeId) + ", empty cut in a particle tree");
            return createLeafNode(std::move(splitParam), nodeId);
        }
        //a child that still holds all shapes extends this path's run of non reducing splits, any other child starts over by passing 0. This is used to avoid long runs of splits that don't reduce the number of shapes in a child and counter infinite loops.
        const size_t chain = splitParam.nonReducingSplitChain + 1;
        const std::array<size_t, 2> childChains{geometryInMinimalBox >= numberOfObjects ? chain : 0,
                                                geometryInMaximalBox >= numberOfObjects ? chain : 0};
        //if not more costly, perform the split
        LOG_DEBUG("TreeNodeFactory: Creating SplitNode for nodeId " + std::to_string(nodeId) + (emptyCut ? " (empty cut)" : ""));
        return std::make_shared<SplitNode>(std::move(splitParam), plane, shapeLists, nodeId, childChains,
                                           std::array<std::optional<size_t>, 2>{geometryInMinimalBox, geometryInMaximalBox});
    }
}// namespace kdtree::TreeNodeFactory
