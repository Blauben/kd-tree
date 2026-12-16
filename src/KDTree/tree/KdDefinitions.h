#pragma once

#include "KDTree/util/Constants.h"
#include "KDTree/util/UtilityContainer.h"
#include "thrust/detail/execution_policy.h"
#include "thrust/execution_policy.h"
#include "thrust/system/detail/sequential/for_each.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thrust/execution_policy.h>
#include <thrust/for_each.h>
#include <thrust/tuple.h>
#include <tuple>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace kdtree {

    /**
     * Types whose size is known at compile time via std::tuple_size (std::array, std::tuple, ...).
     */
    template<typename T>
    concept StaticallySized = requires { std::tuple_size<std::remove_cvref_t<T>>::value; };

    /**
     * Concept for a Vertex-like type: any indexed container with elements convertible to double.
     * If the size is known at compile time it has to be {@link constants::DIMENSIONS}, so e.g. a std::array<float, 2>
     * gets rejected right at the call instead of reading past its end. Runtime sized ones (std::vector) can't be checked.
     */
    template<typename T>
    concept VertexLike = requires(const T &v, size_t i) {
        { v[i] } -> std::convertible_to<double>;
    } && (!StaticallySized<T> || std::tuple_size_v<std::remove_cvref_t<T>> == constants::DIMENSIONS);

    // Concrete internal vertex type used throughout the implementation
    using Vertex = std::array<double, constants::DIMENSIONS>;
    static_assert(VertexLike<Vertex>);

    /**
     * Converts any VertexLike into a Vertex by static_casting the first DIMENSIONS coordinates to double.
     * @param vertex The vertex to convert.
     * @return the converted vertex.
     */
    template<VertexLike V>
    [[nodiscard]] constexpr Vertex toVertex(const V &vertex) {
        return [&vertex]<size_t... I>(std::index_sequence<I...>) {
            return Vertex{static_cast<double>(vertex[I])...};
        }(std::make_index_sequence<constants::DIMENSIONS>{});
    }

    /**
     * Allow KDTree data to be dynamic or static to avoid dangling references.
     */
    using VertexHandle = std::variant<Vertex, const Vertex *>;

    /**
     * Alias for an array of size 3 (size_t)
     * @example for the vertex indices in a triangular face.
     */
    using IndexVector = std::vector<size_t>;

    /**
     * Alias for a triplet of arrays of size 3
     * @example for the segment of a triangular face
     */
    using VertexTriplet = std::array<Vertex, 3>;

    /**
     * Assigns an integer index to the coordinate axes
     *
     * Used to specify coordinates. E.g. CoordinateArray[Direction]
     */
    enum class Direction {
        X = 0,
        Y = 1,
        Z = 2
    };
    //enum names can't be generated from a constant, so at least yell when they drift apart
    static_assert(static_cast<size_t>(Direction::Z) + 1 == constants::DIMENSIONS,
                  "Direction needs exactly one enumerator per dimension (0 .. DIMENSIONS - 1)");

    /**
     * All directions in axis order, one per dimension.
     */
    inline constexpr auto ALL_DIRECTIONS = [] {
        std::array<Direction, constants::DIMENSIONS> directions{};
        for (size_t axis = 0; axis < directions.size(); ++axis) {
            directions[axis] = static_cast<Direction>(axis);
        }
        return directions;
    }();

    /**
     * Overloads the output stream operator for Direction enum class.
     * @param os The output stream.
     * @param direction The Direction enum value to be printed.
     * @return The output stream with the Direction value appended.
     */
    std::ostream &operator<<(std::ostream &os, const Direction &direction);


    /**
     * Returns the normal vector for a direction.
     * @param direction The direction to return the normal vector for.
     * @return The normal vector.
     */
    Vertex normal(Direction direction);

    /**
     * A set that stores indices of the object vector in the KDTree. This effectively corresponds to a set of shapes. For performance purposes a std::vector is used instead of a std::set.
     */
    using ObjectIndexVector = std::vector<size_t>;

    /**
    * Shape sets contained in an array. Used by the KDTree to divide a bounding boxes included shapes into smaller subsets. For the semantic purpose of the contained sets please refer to the comments in the usage context.
     */
    template<size_t Number>
    using ObjectIndexVectors = std::array<std::unique_ptr<ObjectIndexVector>, Number>;

    template<typename T>
    const Vertex &asVertex(const T &object) {
        if constexpr (std::is_same_v<T, VertexHandle>) {
            // Handle variant: extract either Vertex or pointer to it
            if (const auto *ptr = std::get_if<const Vertex *>(&object)) {
                return **ptr;
            }
            return std::get<Vertex>(object);
        } else if constexpr (std::is_pointer_v<T>) {
            // Handle raw pointers
            return *object;
        } else {
            // Direct value
            return object;
        }
    }

    /**
    * Calculates the min and max coordinate values for each dimension of the elements supplied.
    * @param elements the container of whose elements to search for min and max ccordinates
    * @return the findings formatted in a pair of new elements. E.g <(0,0,0) , (1,1,1)> if the container {(0,0,1), (1,1,0)} is passed.
    */
    template<util::Container C>
    std::pair<Vertex, Vertex> findMinMaxCoordinates(const C &elements)
        requires std::is_same_v<typename C::value_type, Vertex> || std::is_same_v<typename C::value_type, VertexHandle>
    {
        //return empty box centered at the origin if no vertices provided
        if (elements.empty()) {
            return {Vertex{}, Vertex{}};
        }
        //initialize values from the array -> even if only one vertex is provided the box is still correct without executing the loop.
        Vertex min = asVertex(elements[0]);
        Vertex max = asVertex(elements[0]);

        //test each vertex for proximity to the origin and find minima and maxima
        for (const auto &vertex: elements) {
            const auto &coords = asVertex(vertex);
            // test each dimension separately
            for (size_t i = 0; i < coords.size(); ++i) {
                min[i] = std::min(min[i], coords[i]);
                max[i] = std::max(max[i], coords[i]);
            }
        }
        return {min, max};
    }
}// namespace kdtree
