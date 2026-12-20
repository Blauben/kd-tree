#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <variant>

#include "KDTree/plane_selection/PlaneSelectionAlgorithm.h"
#include "KDTree/tree/KdDefinitions.h"
#include "KDTree/tree/LeafNode.h"
#include "KDTree/tree/SplitNode.h"
#include "KDTree/tree/SplitParam.h"
#include "KDTree/tree/TreeNode.h"
#include "KDTree/util/Constants.h"

namespace kdtree {
    struct SplitParam;
}// namespace kdtree


/**
     * Factory class for building TreeNodes. {@link TreeNode}
     */
namespace kdtree::TreeNodeFactory {
    /**
        * Builds a new TreeNode for a KDTree. {@link KDTree}
        * @param splitParam Parameters for intersection testing and child node creation. {@link SplitParam}
        * The node gets a unique id from the tree's NodeRegister, which simply counts up in creation order.
        * @return A shared pointer to the new TreeNode.
         */
    std::shared_ptr<TreeNode> createTreeNode(const SplitParam &splitParam);

    /**
     * Same as above, but takes over splitParam (and its shape/event list) instead of copying it.
     * @param splitParam Parameters for intersection testing and child node creation. {@link SplitParam}
     * @return A shared pointer to the new TreeNode.
     */
    std::shared_ptr<TreeNode> createTreeNode(SplitParam &&splitParam);
}// namespace kdtree::TreeNodeFactory
