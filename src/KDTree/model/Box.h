#pragma once

#include "KDTree/model/GeometryObject.h"
#include "KDTree/model/Plane.h"
#include "KDTree/tree/KdDefinitions.h"

#include <array>
#include <cstddef>
#include <ranges>
#include <stdexcept>

namespace kdtree {
    /**
     * Defines a rectangular box by taking two opposite corner points. First is the point closest to the origin and second is the point farthest away.
     */
    struct Box {
        /**
         * The point closer to the origin, thus minimal
         */
        Vertex minPoint;
        /**
         * The point further away from the origin, thus maximal.
         */
        Vertex maxPoint;

        /**
         * Calculates the intersection points of a ray and a box.
         * @param origin The origin of the ray.
         * @param inverseRay The inverse ray direction vector of the ray to be intersected (used for faster calculations).
         * @return Parameters t of the equation $ intersection_point = origin + t * ray $ for the entry and exit intersection points.
         */
        [[nodiscard]] std::pair<double, double> rayBoxIntersection(const Vertex &origin, const Vertex &inverseRay) const;

        /**
         * Ray parameter t where the ray crosses the plane of each box face, per axis for the min and the max face.
         * A child box from {@link splitBox} only differs in one face (the split plane), so the ray traversal hands
         * these down and swaps that one value instead of redoing all six faces per node.
         */
        struct RaySlabs {
            Vertex tMin;
            Vertex tMax;
        };

        /**
         * The face crossings of a ray for this box, see {@link RaySlabs}.
         * @param origin The origin of the ray.
         * @param inverseRay The inverse ray direction vector.
         * @return t per face.
         */
        [[nodiscard]] RaySlabs raySlabs(const Vertex &origin, const Vertex &inverseRay) const;

        /**
         * Entry and exit parameter from the face crossings, rayBoxIntersection(o, r) == rayEnterExit(raySlabs(o, r), r).
         * @param slabs The face crossings.
         * @param inverseRay The inverse ray direction vector of the same ray.
         * @return Parameters t of the entry and exit intersection points.
         */
        [[nodiscard]] static std::pair<double, double> rayEnterExit(const RaySlabs &slabs, const Vertex &inverseRay);

        /**
        * Calculates the surface area of a box.
        * @return the surface area
        */
        [[nodiscard]] double surfaceArea() const;

        /**
       * Splits this box into two new boxes.
       * @param plane the plane by which to split the original box.
       * @return a pair of boxes that result by splitting this box.
       */
        [[nodiscard]] std::pair<Box, Box> splitBox(const Plane &plane) const;

        /**
        * Finds the minimal bounding box for a set of vertices.
        * @param vertices the set of vertex coordinates for which to find the box
        * @return the bounding box {@link Box}
        */
        template<typename Container>
        static Box getBoundingBox(const Container &vertices) {
            using namespace util;
            return Box(findMinMaxCoordinates<Container>(vertices));
        }

        /**
         * Checks if a vertex lies in this box. Used for testing purposes. Useful for moving vertices to determine whether they are still contained in the same box after movement.
         * @param vertex The vertex to be checked.
         * @param tolerance The tolerance is interpreted as a fraction of the box's diagonal length. As some vertices might lie exactly on the box boundary (some even by construction!), this tolerance is used to still consider vertices that are close enough to the box as contained in the box.
         * @return whether the vertex is contained in the box within the given tolerance.
         */
        bool isVertexInBox(const Vertex &vertex, double tolerance) const;

        /**
         * Corner points of a shape clipped to a box. Fixed capacity on the stack, a clipped shape can't grow past
         * {@link constants::CLIPPED_POLYGON_CAPACITY} corners, so no heap allocation per clip.
         */
        class ClippedPolygon {
        public:
            using value_type = Vertex;

            void push_back(const Vertex &vertex) {
                //only reachable through float noise on degenerate shapes or shapes with too many corners
                if (_count == _points.size()) {
                    throw std::length_error("Clipped polygon exceeds CLIPPED_POLYGON_CAPACITY corners");
                }
                _points[_count++] = vertex;
            }

            void clear() {
                _count = 0;
            }

            [[nodiscard]] size_t size() const {
                return _count;
            }

            [[nodiscard]] bool empty() const {
                return _count == 0;
            }

            const Vertex &operator[](const size_t index) const {
                return _points[index];
            }

            [[nodiscard]] auto begin() const {
                return _points.cbegin();
            }

            [[nodiscard]] auto end() const {
                return _points.cbegin() + static_cast<std::ptrdiff_t>(_count);
            }

        private:
            std::array<Vertex, constants::CLIPPED_POLYGON_CAPACITY> _points{};
            size_t _count{0};
        };

        /**
        * Takes the corners of a shape and clips them to this box. If all the points lie in the box no changes are made but if points lie outside of the box they are linearly interpolated onto the box.
        * Uses the Sutherland-Hodgman-Algorithm.
        * @param object The shape to be clipped. Must not have more than {@link constants::MAX_SHAPE_CORNERS} corners.
        * @return The new corner points of the clipped shape.
        */
        [[nodiscard]] ClippedPolygon clipToVoxel(const GeometryObject &object) const;

        /**
         * Bounding box of the object clipped to this box, i.e. getBoundingBox(clipToVoxel(object)) without allocating.
         * @param object The shape to be clipped.
         * @return The bounding box of the clipped shape.
         */
        [[nodiscard]] Box clippedBoundingBox(const GeometryObject &object) const;

        explicit Box(const std::pair<Vertex, Vertex> &pair);
        Box();

        friend std::ostream &operator<<(std::ostream &os, const Box &box);

    private:
        /**
         * Takes a plane and a set of vertices and clips them accordingly.
         * Used as a sub procedure by the Sutherland-Hodgman-Algorithm.
         * @param plane The plane to split the vertices by
         * @param flipPlaneNormal Specifies which side of the plane is inside (In the direction or opposite of the plane normal).
         * @param source The vertices to be transformed to lie on the inside of the plane.
         * @param dest The transformed vertices.
         */
        static void clipToVoxelPlane(const Plane &plane, bool flipPlaneNormal, const ClippedPolygon &source, ClippedPolygon &dest);
    };
}// namespace kdtree
