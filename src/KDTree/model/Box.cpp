#include "KDTree/model/Box.h"

#include <limits>

namespace kdtree {
    std::pair<double, double> Box::rayBoxIntersection(const Vertex &origin, const Vertex &inverseRay) const {
        return rayEnterExit(raySlabs(origin, inverseRay), inverseRay);
    }

    Box::RaySlabs Box::raySlabs(const Vertex &origin, const Vertex &inverseRay) const {
        //calculate the parameter t in $ origin + t * ray = point $
        const auto lambdaIntersectSlabPoint = [&origin, &inverseRay](const Vertex &point) {
            using namespace util;
            Vertex result{};
            for (const auto &direction: ALL_DIRECTIONS) {
                result[static_cast<size_t>(direction)] = Plane(point, direction).rayPlaneIntersection(origin, inverseRay);
            }
            return result;
        };
        //intersections with slabs defined through minPoint and maxPoint
        return {lambdaIntersectSlabPoint(minPoint), lambdaIntersectSlabPoint(maxPoint)};
    }

    std::pair<double, double> Box::rayEnterExit(const RaySlabs &slabs, const Vertex &inverseRay) {
        //t_enter: point where all slabs have been entered, t_exit: point where the first slab has been exited
        double t_enter{-std::numeric_limits<double>::infinity()};
        double t_exit{std::numeric_limits<double>::infinity()};
        for (size_t axis = 0; axis < constants::DIMENSIONS; ++axis) {
            // if ray is shot in positive ray direction then minPoint slab is hit before max point slab -> min point slab holds the entry point and max point slab the exit point
            // otherwise max point slab is hit first and then min point slab after
            const bool negative = inverseRay[axis] < 0;
            t_enter = std::max(t_enter, negative ? slabs.tMax[axis] : slabs.tMin[axis]);
            t_exit = std::min(t_exit, negative ? slabs.tMin[axis] : slabs.tMax[axis]);
        }
        return {t_enter, t_exit};
    }

    double Box::surfaceArea() const {
        //sum over the 2 * DIMENSIONS faces, each face is the product of all extents except its own axis.
        //in 3D: 2 * (wl + wh + lh)
        double area = 0.0;
        for (size_t faceAxis = 0; faceAxis < constants::DIMENSIONS; ++faceAxis) {
            double face = 1.0;
            for (size_t axis = 0; axis < constants::DIMENSIONS; ++axis) {
                if (axis != faceAxis) {
                    face *= std::abs(maxPoint[axis] - minPoint[axis]);
                }
            }
            area += face;
        }
        return 2 * area;
    }

    std::pair<Box, Box> Box::splitBox(const Plane &plane) const {
        //clone the original box two times -> modify clones to become child boxes defined by the splitting plane
        Box box1{*this};
        Box box2{*this};
        const Direction &axis{plane.orientation};
        //Shift edges of the boxes to match the plane
        box1.maxPoint[static_cast<int>(axis)] = plane.axisCoordinate;
        box2.minPoint[static_cast<int>(axis)] = plane.axisCoordinate;
        return std::make_pair(box1, box2);
    }

    bool Box::isVertexInBox(const Vertex &vertex, double tolerance) const {
        using namespace util;
        auto diagonalLength = euclideanNorm(maxPoint - minPoint);
        return std::ranges::all_of(ALL_DIRECTIONS.begin(), ALL_DIRECTIONS.end(), [&](const Direction direction) {
            const int index{static_cast<int>(direction)};
            return !(vertex[index] <= minPoint[index] - tolerance * diagonalLength || vertex[index] >= maxPoint[index] + tolerance * diagonalLength);
        });
    }

    Box::ClippedPolygon Box::clipToVoxel(const GeometryObject &object) const {
        //ping pong between two stack buffers, each pass reads the output of the previous one.
        //flip by index instead of std::swap, swapping std::arrays copies every element
        std::array<ClippedPolygon, 2> buffers{};
        size_t current = 0;
        for (size_t i = 0; i < object.getIndexVector().size(); ++i) {
            buffers[current].push_back(object[i]);
        }
        //every plane defined by the maxPoint has to flip its normal because the normals have to point inside the bounding box.
        bool flipPlane = false;
        for (const Direction direction: ALL_DIRECTIONS) {
            const auto axis = static_cast<size_t>(direction);
            for (const auto &plane: {Plane(minPoint, direction), Plane(maxPoint, direction)}) {
                //all points inside this face: the clip would only hand back the same points rotated by one, same
                //edges, same box. usually the shape only crosses the split plane, so this skips most of the 6 passes
                const bool allInside = std::ranges::all_of(buffers[current], [&plane, axis, flipPlane](const Vertex &point) {
                    return (point[axis] - plane.axisCoordinate) * (flipPlane ? -1. : 1.) >= 0.0;
                });
                if (!allInside) {
                    const size_t next = current ^ 1;
                    buffers[next].clear();
                    clipToVoxelPlane(plane, flipPlane, buffers[current], buffers[next]);
                    current = next;
                }
                flipPlane = !flipPlane;
            }
        }
        return buffers[current];
    }

    Box Box::clippedBoundingBox(const GeometryObject &object) const {
        return getBoundingBox(clipToVoxel(object));
    }

    Box::Box(const std::pair<Vertex, Vertex> &pair)
        : minPoint{pair.first}, maxPoint{pair.second} {
    }

    Box::Box()
        : minPoint{0.0, 0.0, 0.0}, maxPoint{0.0, 0.0, 0.0} {
    }

    std::ostream &operator<<(std::ostream &os, const Box &box) {
        const auto printPoint = [&os](const Vertex &point) {
            os << "(";
            for (size_t axis = 0; axis < point.size(); ++axis) {
                os << (axis == 0 ? "" : ",") << point[axis];
            }
            os << ")";
        };
        os << "[";
        printPoint(box.minPoint);
        os << " - ";
        printPoint(box.maxPoint);
        os << "]";
        return os;
    }

    void Box::clipToVoxelPlane(const Plane &plane, const bool flipPlaneNormal, const ClippedPolygon &source,
                               ClippedPolygon &dest) {
        using namespace util;
        //the distance is interpreted in the normal direction, negative values are in opposite direction of the normal.
        auto distanceMeasures = [&plane, &flipPlaneNormal](
                                        const Vertex &point) -> double {
            // works for arbitrary plane orientations:
            // return dot(point - plane.originPoint(), plane.normal(flipPlaneNormal));
            // only works for axis aligned planes:
            return (point[static_cast<int>(plane.orientation)] - plane.axisCoordinate) * (flipPlaneNormal ? -1. : 1.);
        };
        static constexpr auto isInside = [](const double distance) { return distance >= 0.0; };
        static constexpr auto intersectionPoint = [](const Vertex &from, const Vertex &to, const double distanceFrom,
                                                     const double distanceTo) {
            // solve for t in $ [(t * from + (1-t) * to ) - origin] * normal = 0 $
            // equation explained: search for a point on the plane defined by $ (point - origin) * normal $, where point is linearly interpolated using vectors from and to.
            const double t{distanceTo / (distanceTo - distanceFrom)};
            return from * t + to * (1.0 - t);
        };
        for (size_t i{0}; i < source.size(); i++) {
            const Vertex &from{source[i]};
            const Vertex &to{source[(i + 1) % source.size()]};
            // $ (from - origin) * normal = cos alpha * |from - origin| * |normal| = cos alpha * |from - origin| * 1 $ ^= distance of from to the plane in the direction of the normal.
            const auto distanceFrom = distanceMeasures(from);
            const auto distanceTo = distanceMeasures(to);
            if (isInside(distanceFrom) && isInside(distanceTo)) {
                dest.push_back(to);
            } else if (isInside(distanceFrom) && !isInside(distanceTo)) {
                dest.push_back(intersectionPoint(from, to, distanceFrom, distanceTo));
            } else if (!isInside(distanceFrom) && isInside(distanceTo)) {
                dest.push_back(intersectionPoint(from, to, distanceFrom, distanceTo));
                dest.push_back(to);
            } else if (!isInside(distanceFrom) && !isInside(distanceTo) && source.size() == 1) {
                throw std::runtime_error("Algorithmic Error! Single Point outside the voxel passed to Box::clipToVoxel");
            }
        }
    }
}// namespace kdtree
