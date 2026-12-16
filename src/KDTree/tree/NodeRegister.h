#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "KDTree/util/Constants.h"

namespace kdtree {

    // forward declaration
    class LeafNode;

    class NodeRegister {
    public:
        NodeRegister() = default;
        ~NodeRegister() = default;

        /**
         * Next free node id of this tree. Atomic since children are built lazily, possibly from several threads at once.
         */
        std::atomic<size_t> nodeIdCounter{0};

        /**
         * Hands out a fresh node id, just counts up from 0.
         */
        size_t nextNodeId();

        /**
         * Register a weak_ptr to this LeafNode in the leaf node registry.
         * Should be called by TreeNodeFactory after creating a shared_ptr.
         */
        void registerLeafNode(const std::shared_ptr<LeafNode> &node);

        /**
         * Removes all expired weak_ptr references to already deleted LeafNodes from the leafNode register.
         */
        void removeExpired();

        /**
         * Explicitly unregisters a specific LeafNode from the leafNodes registry.
         * Should be called during LeafNode destruction to safely remove itself without
         * accessing invalid weak_ptr control blocks.
         */
        void unregisterLeafNode(const std::shared_ptr<LeafNode> &node);

        /**
         * Drops all registered leaf nodes, e.g. when the tree gets rebuilt.
         */
        void clearLeafNodes();

        /**
         * Number of registered leaf nodes (expired ones included until removeExpired() runs).
         */
        [[nodiscard]] size_t leafNodeCount();

        /**
         * Whether the predicate holds for any registered leaf node that is still alive.
         * Shards are checked one after another, so leaves registered concurrently may or may not be seen.
         */
        bool anyLeafNode(const std::function<bool(LeafNode &)> &predicate);

        /**
         * Calls the visitor for every registered leaf node that is still alive.
         * Runs under the shard's lock, so the visitor must not register or unregister leaves (i.e. no tree building in there).
         * Shards are visited one after another, so leaves registered concurrently may or may not be seen.
         */
        void forEachLeafNode(const std::function<void(LeafNode &)> &visitor);

    private:
        /**
         * Stores pointers to leaf nodes for global access, e.g. to check if a tree rebuild is needed due to vertex
         * movement outside the leaf node's bounding box. The pointers are stored as weak_ptrs to avoid memory leaks and
         * dangling pointers when leaf nodes are destroyed.
         * Split into shards with a lock each: every leaf gets registered while building, and with one lock for all of
         * them the build threads mostly queued up there. A thread always registers into the same shard.
         */
        struct alignas(64) LeafShard {
            std::mutex mutex;
            std::vector<std::weak_ptr<LeafNode>> leafNodes;
        };

        /**
         * Array of leaf shards, each with its own lock.
         * This allows for concurrent access to the leaf node registry without contention.
         */
        std::array<LeafShard, constants::LEAF_SHARD_COUNT> _leafShards{};
    };
}// namespace kdtree
