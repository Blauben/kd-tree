#include "KDTree/tree/LeafNode.h"

namespace kdtree {
    LeafNode::LeafNode(SplitParam splitParam, const size_t nodeId)
        : TreeNode(std::move(splitParam), nodeId, true) {
        //convert right here instead of lazily on the first ray: the constructor runs exactly once, so no once flag
        //and no check per ray. lazily built leaves only exist because a ray hit them anyway, and the index list is
        //way smaller than the events (one index vs. up to 2 * DIMENSIONS events per shape)
        if (std::holds_alternative<PlaneEventVector>(_splitParam->boundObjects)) {
            LOG_DEBUG("LeafNode: Converting PlaneEventVector to Geometry for nodeId " + std::to_string(nodeId));
            _splitParam->boundObjects = convertEventsToGeometry(_splitParam->boundObjects);
        }
        _empty = std::get<ObjectIndexVector>(_splitParam->boundObjects).empty();
        LOG_DEBUG("LeafNode: Constructed with nodeId " + std::to_string(nodeId));
    }

    bool LeafNode::isEmpty() const {
        return _empty;
    }

    LeafNode::~LeafNode() {
        LOG_DEBUG("LeafNode: Destroyed with nodeId " + std::to_string(nodeId));
        // Do NOT call removeExpired() here - it attempts to call expired() on weak_ptrs
        // while the control block of the dying node may be invalid, causing segfaults.
        // Periodic cleanup should be done elsewhere (e.g., in tree destruction or separate cleanup calls).
    }

    bool LeafNode::needTreeRebuild() {
        for (const auto &handle: std::get<ObjectIndexVector>(_splitParam->boundObjects)) {
            const GeometryObject &object = _splitParam->geometryObjects[handle];
            // index access instead of getVertices(), no vector alloc per object
            for (size_t i = 0; i < object.getIndexVector().size(); ++i) {
                if (!_splitParam->boundingBox.isVertexInBox(object[i], constants::EPSILON_VERTEX_BOX_TOLERANCE)) {
                    return true;
                }
            }
        }
        return false;
    }

    std::vector<std::pair<size_t, Vertex>> LeafNode::getContainedParticles() {
        if (!_splitParam->particleMode) {
            LOG_ERROR("LeafNode: getContainedParticles called on a non-particle KDTree node with nodeId " + std::to_string(this->nodeId));
            throw std::logic_error("Error: getContainedParticles called on a non-particle KDTree node.");
        }
        const ObjectIndexVector &boundObjects{std::get<ObjectIndexVector>(_splitParam->boundObjects)};
        std::vector<std::pair<size_t, Vertex>> particles{};
        particles.reserve(boundObjects.size());
        for (const auto &objIndex: boundObjects) {
            const GeometryObject &object = _splitParam->geometryObjects[objIndex];
            particles.emplace_back(object.getIndexVector()[0], object[0]);
        }
        return particles;
    }

    void LeafNode::getIntersections(const Vertex &origin, const Vertex &ray,
                                    std::set<Vertex> &intersections) {
        LOG_DEBUG("LeafNode: getIntersections called for nodeId ", std::to_string(this->nodeId));
        const ObjectIndexVector &boundObjects{std::get<ObjectIndexVector>(_splitParam->boundObjects)};
        //traverses all contained faces and performs intersection tests with them -> store results in the buffer passed in the arguments
        //leaves are small by construction, so below the threshold a plain sequential pass avoids both parallel dispatch and locking overhead
        if (boundObjects.size() > constants::LEAF_THRUST_PARALLEL_THRESHOLD) {
            std::mutex writeLock{};
            thrust::for_each(thrust::device, boundObjects.cbegin(), boundObjects.cend(),
                             [this, &ray, &origin, &intersections, &writeLock](const size_t objIndex) {
                                 const std::optional<Vertex> intersection = rayIntersectsObject(
                                         origin, ray, _splitParam->geometryObjects[objIndex]);
                                 if (intersection.has_value()) {
                                     std::unique_lock lock(writeLock);
                                     intersections.insert(intersection.value());
                                 }
                             });
        } else {
            for (const size_t objIndex: boundObjects) {
                const std::optional<Vertex> intersection = rayIntersectsObject(
                        origin, ray, _splitParam->geometryObjects[objIndex]);
                if (intersection.has_value()) {
                    intersections.insert(intersection.value());
                }
            }
        }
        LOG_DEBUG("LeafNode: getIntersections finished for nodeId " + std::to_string(this->nodeId));
    }

    std::optional<Vertex> LeafNode::rayIntersectsObject(const Vertex &rayOrigin, const Vertex &rayVector,
                                                        const GeometryObject &object) {
        if (object.getIndexVector().size() == 3) {
            // stack array instead of getVertices(), the latter heap-allocates a vector per ray-object intersection test
            return rayIntersectsTriangle(rayOrigin, rayVector, {object[0], object[1], object[2]});
        }
        if (object.getIndexVector().size() == 1) {
            return rayIntersectsPoint(rayOrigin, rayVector, object[0]);
        }
        LOG_ERROR("LeafNode: rayIntersectsObject called with invalid object (neither triangle nor point)");
        throw std::runtime_error("Error: rayIntersectsObject called with neither a triangle nor a point.");
    }

    std::optional<Vertex> LeafNode::rayIntersectsTriangle(const Vertex &rayOrigin, const Vertex &rayVector,
                                                          const std::array<Vertex, 3> &triangleVertices) {
        // Adapted Möller–Trumbore intersection algorithm
        // see https://en.wikipedia.org/wiki/Möller–Trumbore_intersection_algorithm
        //needs the cross product, so 3D only
        static_assert(constants::DIMENSIONS == 3, "Möller-Trumbore ray-triangle intersection only works in 3D");
        using namespace kdtree;
        using namespace util;
        const Vertex edge1 = triangleVertices[1] - triangleVertices[0];
        const Vertex edge2 = triangleVertices[2] - triangleVertices[0];
        const Vertex h = cross(rayVector, edge2);
        const double a = dot(edge1, h);
        if (a > -constants::EPSILON_ZERO_OFFSET && a < constants::EPSILON_ZERO_OFFSET) {
            return std::nullopt;
        }

        const double f = 1.0 / a;
        const Vertex s = rayOrigin - triangleVertices[0];
        const double u = f * dot(s, h);
        if (u < 0.0 || u > 1.0) {
            return std::nullopt;
        }
        const Vertex q = cross(s, edge1);
        const double v = f * dot(rayVector, q);
        if (v < 0.0 || u + v > 1.0) {
            return std::nullopt;
        }

        const double t = f * dot(edge2, q);
        if (t > constants::EPSILON_ZERO_OFFSET) {
            return rayOrigin + rayVector * t;
        }
        return std::nullopt;
    }

    std::optional<Vertex> LeafNode::rayIntersectsPoint(const Vertex &rayOrigin, const Vertex &rayVector, const Vertex &center) {
        using namespace util;

        // Vector from ray origin to sphere center
        const Vertex oc = rayOrigin - center;

        // Calculate the nearest intersection point
        const double t = -dot(rayVector, oc) / dot(rayVector, rayVector);

        const Vertex intersection = rayOrigin + rayVector * t;

        const double distance = dot(intersection - center, intersection - center);
        if (distance > constants::EPSILON_RAY_POINT_OFFSET) {
            return std::nullopt;
        }

        // Return the intersection point
        return intersection;
    }

    std::string LeafNode::toString() const {
        std::stringstream sstream{};
        sstream << "LeafNode ID: " << this->nodeId << ", Depth: " << this->depth << std::endl;
        return sstream.str();
    }

    std::ostream &operator<<(std::ostream &os, const LeafNode &node) {
        os << node.toString();
        return os;
    }
}// namespace kdtree
