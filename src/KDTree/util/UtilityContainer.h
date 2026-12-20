/*
 * This file is adapted from:
 *   https://https://github.com/esa/polyhedral-gravity-model
 *
 * Original authors: Schuhmacher, J., Blazquez, E., Gratl, F., Izzo, D., & Gómez, P.
 * License: GPL-3.0
 */

#pragma once

#include "Constants.h"
#include "pragma.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <iterator>
#include <memory>
#include <numeric>
#include <set>
#include <string>
#include <utility>

namespace kdtree::util {
    /**
     * Alias for two-dimensional array with size M and N.
     * M is the major size.
     */
    template<typename T, size_t M, size_t N>
    using Matrix = std::array<std::array<T, N>, M>;


    /**
     * A concept for containers like std::array or std::vector.
     * The container must have a value_type, a size() method and support the [] operator.
     * @tparam T the type to check
     */
    template<typename T>
    concept Container = requires(T a) {
        typename T::value_type;
        { a.size() } -> std::convertible_to<size_t>;
        { a[0] };
    };

    /**
     * Applies a binary function to elements of two containers piece by piece. The objects must
     * be iterable and should have the same size!
     * @tparam Container an iterable object like an array or vector
     * @tparam BinOp a binary function to apply
     * @param lhs the first container
     * @param rhs the second container
     * @param binOp a binary function like +, -, *, /
     * @return a container containing the result
     */
    template<Container C, typename BinOp>
    C applyBinaryFunction(const C &lhs, const C &rhs, BinOp binOp) {
        C ret = lhs;
        std::transform(std::begin(lhs), std::end(lhs), std::begin(rhs), std::begin(ret), binOp);
        return ret;
    }

    /**
     * Applies a binary function to elements of one container piece by piece. The objects must
     * be iterable. The resulting container consist of the containers' object after the application
     * of the binary function with the scalar as parameter.
     * @tparam Container a iterable object like an array or vector
     * @tparam Scalar a scalar to use on each element
     * @tparam BinOp a binary function to apply
     * @param lhs the first container
     * @param scalar a scalar to use on each element
     * @param binOp a binary function like +, -, *, /
     * @return a container containing the result
     */
    template<Container C, typename Scalar, typename BinOp>
    C applyBinaryFunction(const C &lhs, const Scalar &scalar, BinOp binOp) {
        C ret = lhs;
        std::transform(std::begin(lhs), std::end(lhs), std::begin(ret), [&binOp, &scalar](const Scalar &element) {
            return binOp(element, scalar);
        });
        return ret;
    }

    /**
     * Applies the Operation Minus to two Containers piece by piece.
     * @example {1, 2, 3} - {1, 1, 1} = {0, 1, 2}
     * @tparam Container
     * @param lhs minuend
     * @param rhs subtrahend
     * @return the difference
     */
    template<Container C>
    C operator-(const C &lhs, const C &rhs) {
        return applyBinaryFunction(lhs, rhs, std::minus<>());
    }

    /**
    * Applies the Operation Plus to two Containers piece by piece.
    * @example {1, 2, 3} + {1, 1, 1} = {2, 3, 4}
    * @tparam Container
    * @param lhs addend
    * @param rhs addend
    * @return the sum
    */
    template<Container C>
    C operator+(const C &lhs, const C &rhs) {
        return applyBinaryFunction(lhs, rhs, std::plus<>());
    }

    /**
    * Applies the Operation * to two Containers piece by piece.
    * @example {1, 2, 3} * {2, 2, 2} = {2, 4, 6}
    * @tparam Container
    * @param lhs multiplicand
    * @param rhs multiplicand
    * @return the product
    */
    template<Container C>
    C operator*(const C &lhs, const C &rhs) {
        return applyBinaryFunction(lhs, rhs, std::multiplies<>());
    }

    /**
    * Applies the Operation / to two Containers piece by piece.
    * @example {1, 2, 3} * {1, 2, 3} = {1, 1, 1}
    * @tparam Container
    * @param lhs multiplicand
    * @param rhs multiplicand
    * @return the product
    */
    template<Container C>
    C operator/(const C &lhs, const C &rhs) {
        return applyBinaryFunction(lhs, rhs, std::divides<>());
    }

    /**
    * Applies the Operation + to a Container and a Scalar.
    * @example {1, 2, 3} + 2 = {3, 4, 5}
    * @tparam Container
    * @tparam Scalar
    * @param lhs addend
    * @param scalar addend
    * @return a Container
    */
    template<Container C, typename Scalar>
    C operator+(const C &lhs, const Scalar &scalar) {
        return applyBinaryFunction(lhs, scalar, std::plus<>());
    }

    /**
    * Applies the Operation to a Container and a Scalar.
    * @example {1, 2, 3} 2 = {-1, 0, 1}
    * @tparam Container
    * @tparam Scalar
    * @param lhs minuend
    * @param scalar subtrahend
    * @return a Container
     * TODO This method causes issues with the MVSC 19.31.31107.0? Although it is never used...
    */
    //    template<typename Container, typename Scalar>
    //    Container operator-(const Container &lhs, const Scalar &scalar) {
    //        return applyBinaryFunction(lhs, scalar, std::minus<>());
    //    }

    /**
    * Applies the Operation to a Container and a Scalar.
    * @example {1, 2, 3} * 2 = {2, 4, 6}
    * @tparam Container
    * @tparam Scalar
    * @param lhs multiplicand
    * @param scalar multiplicand
    * @return a Container
    */
    template<Container C, typename Scalar>
    C operator*(const C &lhs, const Scalar &scalar) {
        return applyBinaryFunction(lhs, scalar, std::multiplies<>());
    }

    /**
     * Applies the Operation / to a Container and a Scalar.
     * @example {2, 4, 6} / 2 = {1, 2, 3}
     * @tparam Container
     * @tparam Scalar
     * @param lhs the dividend
     * @param scalar the divisor
     * @return a Container
     */
    template<Container C, typename Scalar>
    C operator/(const C &lhs, const Scalar &scalar) {
        return applyBinaryFunction(lhs, scalar, std::divides<>());
    }

    /**
     * Applies the euclidean norm/ L2-norm to a Container (e.g. a vector)
     * @tparam Container must be iterable
     * @param container e.g. a vector
     * @return an double containing the L2 norm
     */
    template<Container C>
    double euclideanNorm(const C &container) {
        return std::sqrt(std::inner_product(std::begin(container), std::end(container), std::begin(container), 0.0));
    }

    /**
     * Computes the absolute value for each value in the given container
     * @tparam Container a iterable container, containing numerical values
     * @param container the container
     * @return a container with the modified values
     */
    template<Container C>
    C abs(const C &container) {
        C ret = container;
        std::transform(std::begin(container), std::end(container), std::begin(ret),
                       [](const auto &element) { return std::abs(element); });
        return ret;
    }

    /**
     * Computes the determinant with the Sarrus rule for a 3x3 matrix.
     * Notice that for square matrices det(A) = det(A^T).
     * @tparam T a numerical value
     * @param matrix the 3x3 matrix
     * @return the determinant
     */
    template<typename T>
    T det(const Matrix<T, 3, 3> &matrix) {
        return matrix[0][0] * matrix[1][1] * matrix[2][2] + matrix[0][1] * matrix[1][2] * matrix[2][0] +
               matrix[0][2] * matrix[1][0] * matrix[2][1] - matrix[0][2] * matrix[1][1] * matrix[2][0] -
               matrix[0][0] * matrix[1][2] * matrix[2][1] - matrix[0][1] * matrix[1][0] * matrix[2][2];
    }

    /**
     * Computes the transposed of a mxn matrix.
     * @tparam T the type of the matrix elements
     * @tparam M the row number
     * @tparam N the column number
     * @param matrix the matrix to transpose
     * @return the transposed
     */
    template<typename T, size_t M, size_t N>
    Matrix<T, M, N> transpose(const Matrix<T, M, N> &matrix) {
        Matrix<T, N, M> transposed;
        for (size_t i = 0; i < M; ++i) {
            for (size_t j = 0; j < N; ++j) {
                transposed[i][j] = matrix[j][i];
            }
        }
        return transposed;
    }

    /**
    * Returns the cross product of two cartesian vectors. Only exists in 3D, hence the fixed size.
    * @tparam T a number
    * @param lhs left vector
    * @param rhs right vector
    * @return cross product
    */
    template<typename T>
    std::array<T, 3> cross(const std::array<T, 3> &lhs, const std::array<T, 3> &rhs) {
        std::array<T, 3> result{};
        result[0] = lhs[1] * rhs[2] - lhs[2] * rhs[1];
        result[1] = lhs[2] * rhs[0] - lhs[0] * rhs[2];
        result[2] = lhs[0] * rhs[1] - lhs[1] * rhs[0];
        return result;
    }

    /**
     * Calculates the normal N as (first * second) / |first * second| with * being the cross product and first, second
     * as cartesian vectors.
     * @tparam T numerical type
     * @param first first cartesian vector
     * @param second second cartesian vector
     * @return the normal (normed)
     */
    template<typename T>
    std::array<T, 3> normal(const std::array<T, 3> &first, const std::array<T, 3> &second) {
        const std::array<T, 3> crossProduct = cross(first, second);
        const double norm = euclideanNorm(crossProduct);
        return crossProduct / norm;
    }

    /**
    * Returns the dot product of two cartesian vectors.
    * @tparam T a number
    * @param lhs left vector
    * @param rhs right vector
    * @return dot product
    */
    template<typename T, size_t N>
    T dot(const std::array<T, N> &lhs, const std::array<T, N> &rhs) {
        T result{};
        for (size_t i = 0; i < N; ++i) {
            result += lhs[i] * rhs[i];
        }
        return result;
    }

    /**
     * Implements the signum function with a certain EPSILON to absorb rounding errors.
     * @tparam T a numerical (floating point) value
     * @param val the value itself
     * @param cutoffEpsilon the cut-off radius around zero to return 0
     * @return -1, 0, 1 depending on the sign an the given EPSILON
     */
    template<typename T>
    int sgn(T val, double cutoffEpsilon) {
        return val < -cutoffEpsilon ? -1 : val > cutoffEpsilon ? 1
                                                               : 0;
    }

    /**
     * Concatenates two std::array of different sizes to one array.
     * @tparam T the shared type of the arrays
     * @tparam M the size of the first container
     * @tparam N  the size of the second container
     * @param first the first array
     * @param second the second array
     * @return a new array of size M+N with type T
     */
    template<typename T, size_t M, size_t N>
    std::array<T, M + N> concat(const std::array<T, M> &first, const std::array<T, N> &second) {
        std::array<T, M + N> result{};
        size_t index = 0;
        for (const auto &el: first) {
            result[index++] = el;
        }
        for (const auto &el: second) {
            result[index++] = el;
        }
        return result;
    }

    /**
     * Calculates the surface area of a triangle consisting of three cartesian vertices.
     * @tparam T numerical type
     * @return surface area
     */
    template<typename T>
    T surfaceArea(const Matrix<T, 3, 3> &triangle) {
        return 0.5 * euclideanNorm(cross(triangle[1] - triangle[0], triangle[2] - triangle[0]));
    }

    /**
     * Calculates the magnitude between two values and return true if the magnitude
     * between the exponents in greater than 17.
     * @tparam T numerical type
     * @param first first number
     * @param second second number
     * @return true if the difference is too be huge, so that floating point absorption will happen
     */
    template<typename T>
    bool isCriticalDifference(const T &first, const T &second) {
        // 50 is the (log2) exponent of the floating point (1 / 1e-15)
        int x, y;
        std::frexp(first, &x);
        std::frexp(second, &y);
        return std::abs(x - y) > constants::MAX_EXPONENT_DIFFERENCE;
    }

    /**
    * A utility struct that creates an overload set out of all the function objects it inherits from.
    * It allows a lambda function to be used with std::visit in a variant.
    * The lambda function needs to be able to handle all types contained in the variant,
    * and this struct allows it to do so by inheriting the function-call operator from each type.
    * @tparam Ts A template parameter pack representing all types for which the struct should be able to handle.
    *
    * @ref https://en.cppreference.com/w/cpp/utility/variant/visit
    */
    template<class... Ts>
    struct overloaded : Ts... {
        using Ts::operator()...;
    };

    /**
    * This function template provides deduction guides for the overloaded struct.
    * It deduces the template arguments for overloaded based on its constructor arguments
    * thus saving you from explicitly mentioning them while instantiation.
    * @tparam Ts A template parameter pack representing all types that will be passed to the overloaded struct.
    * @param Ts Variable numbers of parameters to pass to the overloaded struct.
    * @return This doesn't return a value, but rather assists in the creation of an overloaded object.
    *          The type of the object will be overloaded<Ts...>.
    *
    * @ref https://en.cppreference.com/w/cpp/utility/variant/visit
    */
    template<class... Ts>
    overloaded(Ts...) -> overloaded<Ts...>;

    namespace detail {

        /**
         * Helper method for the tuple operator+, which expands the tuple into a parameter pack.
         * @tparam Ts types of the tuple
         * @tparam Is indices of the tuple
         * @param t1 first tuple
         * @param t2 second tuple
         * @return a new tuple with the added values
         */
        template<typename... Ts, size_t... Is>
        auto tuple_add(const std::tuple<Ts...> &t1, const std::tuple<Ts...> &t2, std::index_sequence<Is...>) {
            return std::make_tuple(std::get<Is>(t1) + std::get<Is>(t2)...);
        }

    }// namespace detail

    /**
     * Adds the contents of two tuples of the same size and types with the operator +.
     * @tparam Ts types of the tuples
     * @param t1 first tuple
     * @param t2 second tuple
     * @return a new tuple with the added values
     */
    template<typename... Ts>
    auto operator+(const std::tuple<Ts...> &t1, const std::tuple<Ts...> &t2) {
        return detail::tuple_add(t1, t2, std::index_sequence_for<Ts...>{});
    }

    /**
     * Operator << for an array of any size.
     * @tparam T type of the array, must have an << operator overload
     * @tparam N size of the array
     * @param os the ostream
     * @param array the array itself
     * @return ostream
     */
    template<typename T, size_t N>
    std::ostream &operator<<(std::ostream &os, const std::array<T, N> &array) {
        os.operator<<('[');
        os.operator<<(' ');
        std::for_each(array.cbegin(), array.cend(), [&os](const auto &arg) {
            os << arg << ' ';
        });
        os.operator<<(']');
        return os;
    }

    /**
     * Operator << for a set.
     * @tparam T type of the set, must have an << operator overload
     * @param os the ostream
     * @param set the set itself
     * @return ostream
     */
    template<typename T>
    std::ostream &operator<<(std::ostream &os, const std::set<T> &set) {
        os.operator<<('[');
        os.operator<<(' ');
        std::for_each(set.cbegin(), set.cend(), [&os](const auto &arg) {
            os << arg << ' ';
        });
        os.operator<<(']');
        return os;
    }

    template<typename T>
    constexpr const T &asRef(const T &value) noexcept {
        return value;
    }

    template<typename T>
    constexpr const T &asRef(const T *ptr) {
        return *ptr;
    }

    /**
    * Calculates the min and max coordinate values for each dimension of the elements supplied.
    * @param elements the container of whose elements to search for min and max ccordinates
    * @return the findings formatted in a pair of new elements. E.g <(0,0,0) , (1,1,1)> if the container {(0,0,1), (1,1,0)} is passed.
    */
    template<Container C>
    std::pair<typename C::value_type, typename C::value_type> findMinMaxCoordinates(const C &elements) {
        using ValueType = typename C::value_type;
        //return empty box centered at the origin if no vertices provided
        if (elements.empty()) {
            return {{0, 0, 0}, {0, 0, 0}};
        }
        //initialize values from the array -> even if only one vertex is provided the box is still correct without executing the loop.
        ValueType min = elements[0];
        ValueType max = elements[0];

        //test each vertex for proximity to the origin and find minima and maxima
        for (const auto &vertex: elements) {
            // test each dimension separately
            for (size_t i = 0; i < vertex.size(); ++i) {
                asRef(min)[i] = std::min(asRef(min)[i], asRef(vertex)[i]);
                asRef(max)[i] = std::max(asRef(max)[i], asRef(vertex)[i]);
            }
        }
        return {min, max};
    }

    namespace detail {

        /**
         * Stable task parallel merge of two sorted ranges into out (same result as std::merge, ties take a first).
         * Splits at the middle of the bigger range and binary searches the matching spot in the other one.
         * @param cutoff merges up to this many elements run serially with std::merge
         */
        template<typename InIt, typename OutIt>
        void parallelMergeTasks(InIt a0, InIt a1, InIt b0, InIt b1, OutIt out, size_t cutoff) {
            const auto na = static_cast<size_t>(std::distance(a0, a1));
            const auto nb = static_cast<size_t>(std::distance(b0, b1));
            if (na + nb <= cutoff) {
                std::merge(a0, a1, b0, b1, out);
                return;
            }
            InIt am;
            InIt bm;
            //equal elements: a ones stay left of b ones on both branches, so it's stable
            if (na >= nb) {
                am = a0 + na / 2;
                bm = std::lower_bound(b0, b1, *am);
            } else {
                bm = b0 + nb / 2;
                am = std::upper_bound(a0, a1, *bm);
            }
            OutIt outMid = out + std::distance(a0, am) + std::distance(b0, bm);
#pragma omp task default(none) firstprivate(a0, am, b0, bm, out, cutoff)
            parallelMergeTasks(a0, am, b0, bm, out, cutoff);
            parallelMergeTasks(am, a1, bm, b1, outMid, cutoff);
#pragma omp taskwait
        }

        /**
         * Task parallel merge sort. Halves get sorted in separate OpenMP tasks and merged afterwards, the merge
         * is parallel as well (the old serial inplace_merge of the whole range was most of the critical path).
         * Ping-pongs between the range and buf, so nothing gets copied back.
         * Must be called from inside a parallel region to actually run in parallel.
         * @tparam It random access iterator
         * @tparam BufIt random access iterator into a buffer as big as the range
         * @param first begin of the range
         * @param last end of the range
         * @param buf begin of the buffer slot belonging to first
         * @param toBuf whether the sorted result has to end up in buf instead of the range
         * @param cutoff ranges up to this size are sorted serially with std::sort
         */
        template<typename It, typename BufIt>
        void parallelSortTasks(It first, It last, BufIt buf, bool toBuf, size_t cutoff) {
            const auto n = static_cast<size_t>(std::distance(first, last));
            if (n <= cutoff) {
                std::sort(first, last);
                if (toBuf) {
                    std::copy(first, last, buf);
                }
                return;
            }
            const size_t half = n / 2;
            //halves land on the other side, then get merged into the side we want
#pragma omp task default(none) firstprivate(first, half, buf, toBuf, cutoff)
            parallelSortTasks(first, first + half, buf, !toBuf, cutoff);
            parallelSortTasks(first + half, last, buf + half, !toBuf, cutoff);
#pragma omp taskwait
            if (toBuf) {
                parallelMergeTasks(first, first + half, first + half, last, buf, cutoff);
            } else {
                parallelMergeTasks(buf, buf + half, buf + half, buf + n, first, cutoff);
            }
        }

        template<typename It>
        void parallelSortTasks(It first, It last, size_t cutoff) {
            using T = typename std::iterator_traits<It>::value_type;
            const auto n = static_cast<size_t>(std::distance(first, last));
            //uninitialized on purpose, every slot gets written before it is read
            const auto buf = std::make_unique_for_overwrite<T[]>(n);
            parallelSortTasks(first, last, buf.get(), false, cutoff);
        }

    }// namespace detail

    /**
     * Sorts the range in parallel with OpenMP tasks, works with any OpenMP 3.0+ toolchain and falls back to a
     * plain serial sort without OpenMP. Inside an existing parallel region the tasks are spawned into the current
     * team, otherwise a new team is opened for the sort.
     * @tparam It random access iterator
     * @param first begin of the range
     * @param last end of the range
     * @param cutoff ranges up to this size are sorted serially with std::sort
     */
    template<typename It>
    void parallelSort(It first, It last, size_t cutoff = 1 << 14) {
        //not worth spinning up a team for small stuff
        if (static_cast<size_t>(std::distance(first, last)) <= cutoff) {
            std::sort(first, last);
            return;
        }
        if (omp_in_parallel()) {
            detail::parallelSortTasks(first, last, cutoff);
        } else {
#pragma omp parallel default(none) shared(first, last, cutoff)
#pragma omp single
            detail::parallelSortTasks(first, last, cutoff);
        }
    }

}// namespace kdtree::util
