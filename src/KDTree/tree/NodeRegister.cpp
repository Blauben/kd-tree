#include "KDTree/tree/NodeRegister.h"

#include "LeafNode.h"

#include <algorithm>

namespace kdtree {

    namespace {
        //each thread sticks to one shard, handed out round robin the first time it registers something
        size_t shardOfThisThread(const size_t shardCount) {
            static std::atomic<size_t> nextShard{0};
            // thread_local is initialized on the first call and skipped on subsequent calls from the same thread, so each thread gets a unique shard index
            thread_local const size_t shard = nextShard.fetch_add(1, std::memory_order_relaxed);
            return shard % shardCount;
        }
    }// namespace

    size_t NodeRegister::nextNodeId() {
        return nodeIdCounter.fetch_add(1, std::memory_order_relaxed);
    }

    void NodeRegister::registerLeafNode(const std::shared_ptr<LeafNode> &node) {
        auto &shard = _leafShards[shardOfThisThread(constants::LEAF_SHARD_COUNT)];
        std::lock_guard lock(shard.mutex);
        shard.leafNodes.push_back(node);
    }

    void NodeRegister::unregisterLeafNode(const std::shared_ptr<LeafNode> &node) {
        for (auto &shard: _leafShards) {
            std::lock_guard lock(shard.mutex);
            // Remove the weak_ptr pointing to this node by comparing with the shared_ptr
            // This avoids calling expired() on weak_ptrs, which can be unsafe during destruction
            std::erase_if(shard.leafNodes, [&node](const std::weak_ptr<LeafNode> &weakPtr) {
                // safe_ptr will be nullptr if the weak_ptr is expired or doesn't match
                auto safe_ptr = weakPtr.lock();
                return safe_ptr.get() == node.get() || safe_ptr == nullptr;
            });
        }
    }

    void NodeRegister::removeExpired() {
        // Cleanup expired weak_ptr entries from the registry
        for (auto &shard: _leafShards) {
            std::lock_guard lock(shard.mutex);
            std::erase_if(shard.leafNodes, [](const std::weak_ptr<LeafNode> &ptr) {
                return ptr.expired();
            });
        }
    }

    void NodeRegister::clearLeafNodes() {
        for (auto &shard: _leafShards) {
            std::lock_guard lock(shard.mutex);
            shard.leafNodes.clear();
        }
    }

    size_t NodeRegister::leafNodeCount() {
        size_t count = 0;
        for (auto &shard: _leafShards) {
            std::lock_guard lock(shard.mutex);
            count += shard.leafNodes.size();
        }
        return count;
    }

    bool NodeRegister::anyLeafNode(const std::function<bool(LeafNode &)> &predicate) {
        for (auto &shard: _leafShards) {
            std::lock_guard lock(shard.mutex);
            const bool found = std::ranges::any_of(shard.leafNodes, [&predicate](const std::weak_ptr<LeafNode> &leafNodePtr) {
                const auto leafNode = leafNodePtr.lock();
                return leafNode && predicate(*leafNode);
            });
            if (found) {
                return true;
            }
        }
        return false;
    }

    void NodeRegister::forEachLeafNode(const std::function<void(LeafNode &)> &visitor) {
        for (auto &shard: _leafShards) {
            std::lock_guard lock(shard.mutex);
            for (const auto &leafNodePtr: shard.leafNodes) {
                if (const auto leafNode = leafNodePtr.lock()) {
                    visitor(*leafNode);
                }
            }
        }
    }
}// namespace kdtree
