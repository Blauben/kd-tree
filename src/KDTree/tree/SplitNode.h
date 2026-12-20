#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <iosfwd>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "KDTree/tree/KdDefinitions.h"
#include "KDTree/tree/SplitParam.h"
#include "KDTree/tree/TreeNode.h"
#include "KDTree/tree/TreeNodeFactory.h"
#include "KDTree/util/Constants.h"
#include "KDTree/util/LightOnce.h"
#include "KDTree/util/UtilityContainer.h"

namespace kdtree {
    struct SplitParam;

    /**
     * A TreeNode contained in a KDTree that splits the spatial hierarchy into two new sub boxes. Intersection tests are delegated to the child nodes.
     */
    class SplitNode final : public TreeNode {
        /**
         * friend declaration for testing purposes.
         */
        friend class KDTreeTest_AlgorithmRegressionTest_Test;

        /**
        * The SplitNode that contains the bounding box closer to the origin with respect to the split plane
        */
        std::shared_ptr<TreeNode> _lesser;
        /**
        * The SplitNode that contains the bounding box further away from the origin with respect to the split plane
        */
        std::shared_ptr<TreeNode> _greater;
        /**
         * Flags set when child node is created. Index 0 for lesser and 1 for greater.
         */
        std::array<util::LightOnce, 2> _childNodeCreated;
        /**
         * Counts how many of the two children have been built. The lesser and greater children are built via two
         * independent once flags, which gives no happens-before relationship between the two: without this
         * counter, concurrent calls to `getChildNode(0)` and `getChildNode(1)` would race when checking whether
         * both children are already built and `_splitParam` can be freed. Whichever call increments the counter to
         * 2 is guaranteed to see the other call's writes and safely performs the `_splitParam` reset exactly once.
         */
        std::atomic<int> _builtChildCount{0};
        /**
         * Raw pointers to the built children, published inside the once call. Lets the ray traversal skip the once
         * flag and the shared_ptr refcount once a child exists. Ownership stays with _lesser/_greater.
         */
        std::array<std::atomic<TreeNode *>, 2> _childCache{};
        /**
         * Child is a leaf without shapes, the traversal skips those. Written in the once call before the child is
         * published, so it's valid after getChildNode / getChildNodeRaw for that index returned.
         */
        std::array<bool, 2> _childIsEmptyLeaf{false, false};
        /**
        * The plane splitting the two TreeNodes contained in this SplitNode
        */
        Plane _plane;
        /**
         * the bounding box for all shapes contained in this node.
         */
        Box _boundingBox;
        /**
         * Contains the shape lists for the lesser and greater bounding boxes. {@link ObjectIndexVectors}
        */
        std::variant<ObjectIndexVectors<2>, PlaneEventVectors<2>> _shapeLists;
        /**
         * {@link SplitParam::nonReducingSplitChain} for the lesser and greater child.
         */
        std::array<size_t, 2> _childNonReducingChains;
        /**
         * {@link SplitParam::knownObjectCount} for the lesser and greater child, counted by the factory anyway.
         */
        std::array<std::optional<size_t>, 2> _childObjectCounts;

        friend class PlaneIterator;

        /**
         * The actual child decision, given where the ray enters and leaves this box and where it crosses the plane.
         */
        [[nodiscard]] size_t childIndicesForInterval(const Vertex &origin, const Vertex &ray, double t_enter, double t_exit,
                                                     double t_split, std::array<size_t, 2> &childIndices) const;

    public:
        /**
 * Takes parameters from the parent node and stores them for lazy child node creation.
 * @param splitParam Parameters produced during the split that resulted in the creation of this node.
 * @param plane The plane that splits this node's bounding box into two sub boxes. The child nodes are created based on these boxes.
 * @param shapeIndexLists Index sets of the shapes contained in the lesser and greater child nodes. {@link ObjectIndexVector}
 * @param nodeId Unique Id given by the TreeNodeFactory.
 * @param childNonReducingChains {@link SplitParam::nonReducingSplitChain} handed to the lesser and greater child.
 * @param childObjectCounts {@link SplitParam::knownObjectCount} handed to the lesser and greater child, empty = count later.
 */
        SplitNode(SplitParam splitParam, const Plane &plane, std::variant<ObjectIndexVectors<2>, PlaneEventVectors<2>> &shapeIndexLists, size_t nodeId,
                  std::array<size_t, 2> childNonReducingChains = {0, 0}, std::array<std::optional<size_t>, 2> childObjectCounts = {});

        /**
         * Computes the child node decided by the given index (0 for lesser, 1 for greater) if not present already and returns it to the caller.
         * @param index Specifies which node to build. 0 or LESSER for _lesser, 1 or GREATER for _greater.
         * @return the built TreeNode.
        */
        std::shared_ptr<TreeNode> getChildNode(size_t index);

        /**
         * Same as {@link getChildNode}, but returns a non owning pointer and skips the once flag once the child exists.
         * The caller has to keep the tree alive (e.g. by holding the root) while using it.
         * @param index 0 for lesser, 1 for greater.
         * @return the built TreeNode.
         */
        TreeNode *getChildNodeRaw(size_t index);

        /**
         * Whether the child is a leaf without any shapes, i.e. nothing to intersect in there.
         * Only valid after {@link getChildNode} or {@link getChildNodeRaw} returned for the same index.
         * @param index 0 for lesser, 1 for greater.
         * @return true if the child is an empty leaf.
         */
        [[nodiscard]] bool childIsEmptyLeaf(size_t index) const;

        /**
         * Decides which children's boxes are hit by the ray, without building or touching the children.
         * @param origin The point where the ray originates from.
         * @param ray Specifies the ray direction.
         * @param inverseRay The inverse of the ray (1/ray).
         * @param childIndices Filled with the hit child indices (0 lesser, 1 greater), in that order.
         * @return how many entries of childIndices are valid (0 to 2).
         */
        [[nodiscard]] size_t childIndicesForIntersection(const Vertex &origin, const Vertex &ray, const Vertex &inverseRay,
                                                         std::array<size_t, 2> &childIndices) const;

        /**
         * Same decision as the overload above, but with this box's face crossings handed down by the parent instead of
         * recomputed (see {@link Box::RaySlabs}). Also hands out the crossings of the hit children for the next step.
         * @param origin The point where the ray originates from.
         * @param ray Specifies the ray direction.
         * @param inverseRay The inverse of the ray (1/ray).
         * @param slabs Face crossings of this node's box. Turned into the crossings of the first hit child in place
         * (left alone if no child is hit), so the caller can walk on without copying.
         * @param childIndices Filled with the hit child indices (0 lesser, 1 greater), in that order.
         * @param secondSlabs Filled with the face crossings of the second hit child, only if 2 are hit.
         * @return how many entries of childIndices are valid (0 to 2).
         */
        [[nodiscard]] size_t childIndicesForIntersection(const Vertex &origin, const Vertex &ray, const Vertex &inverseRay,
                                                         Box::RaySlabs &slabs, std::array<size_t, 2> &childIndices,
                                                         Box::RaySlabs &secondSlabs) const;

        /**
         * Face crossings of the ray for this node's box, the start of a traversal from this node.
         * @param origin The point where the ray originates from.
         * @param inverseRay The inverse of the ray (1/ray).
         * @return the face crossings, see {@link Box::RaySlabs}.
         */
        [[nodiscard]] Box::RaySlabs raySlabs(const Vertex &origin, const Vertex &inverseRay) const;
        /**
         * Gets the children of this node whose bounding boxes are hit by the ray.
         * @param origin The point where the ray originates from.
         * @param ray Specifies the ray direction.
         * @param inverseRay The inverse of the ray (1/ray), used to speed up calculations where it is divided by ray. Instead, we multiply with inverseRay.
         * @return the child nodes that intersect with the ray
         */
        [[nodiscard]] std::vector<std::shared_ptr<TreeNode>> getChildrenForIntersection(const Vertex &origin, const Vertex &ray, const Vertex &inverseRay);

        /**
         * Generates a string representation of this SplitNode.
         * @return the string representation.
         */
        [[nodiscard]] std::string toString() const override;

        /**
         * Overloads the output stream operator for SplitNode.
         * @param os The output stream.
         * @param node The SplitNode to be printed.
         * @return The output stream with the SplitNode representation appended.
         */
        friend std::ostream &operator<<(std::ostream &os, const SplitNode &node);
    };

}// namespace kdtree
