#pragma once

#include <cstddef>
#include <memory>

#include "KDTree/Logging.h"
#include "KDTree/tree/KdDefinitions.h"
#include "KDTree/tree/SplitParam.h"

namespace kdtree {

    /**
    * Abstract super class for nodes in the {@link KDTree}.
    */
    class TreeNode {
    public:
        virtual ~TreeNode() = default;
        TreeNode(const TreeNode &) = delete;
        TreeNode &operator=(const TreeNode &) = delete;
        TreeNode(TreeNode &&) noexcept;
        TreeNode &operator=(TreeNode &&) noexcept;

        /**
        * The current node's id. Follows the convention that the left child gets the id 2 * <current_id> + 1 and
        * the right child 2 * <currrent_id> + 2. Starts with 0 at the root node.
        * Only unique up to depth 63, deeper ids overflow. Use {@link depth} for the depth instead.
         */
        size_t nodeId;

        /**
         * Depth of this node in the tree, 0 for the root.
         */
        size_t depth;

        /**
         * Converts the node to a string representation.
         * @return the string representation of the node.
         */
        [[nodiscard]] virtual std::string toString() const = 0;

        /**
         * Whether this is a LeafNode (otherwise a SplitNode). Plain flag so the ray traversal can static_cast
         * instead of paying for dynamic_pointer_cast on every node.
         */
        [[nodiscard]] bool isLeaf() const;

        /**
         * Overloads the output stream operator for TreeNode.
         * @param os The output stream.
         * @param node The TreeNode to be printed.
         * @return The output stream with the TreeNode representation appended.
         */
        friend std::ostream &operator<<(std::ostream &os, const TreeNode &node);

    protected:
        /**
        * Protected constructor intended only for child classes. Please use {@link TreeNodeFactory} instead.
        */
        explicit TreeNode(SplitParam splitParam, size_t nodeId, bool isLeaf);
        /**
         * See {@link isLeaf}.
         */
        bool _isLeaf;
        /**
        * Stores parameters required for building child nodes lazily. Gets freed if the Node is an inner node and after both children are built.
        */
        std::unique_ptr<SplitParam> _splitParam;
    };

}// namespace kdtree
