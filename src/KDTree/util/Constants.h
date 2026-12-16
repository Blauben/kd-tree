#pragma once

#include <cstddef>
#include <cstdint>

namespace kdtree::constants {

    // ============================================================================
    // Floating Point Arithmetic Constants
    // ============================================================================

    /**
     * The EPSILON used to determine a radius around zero to use as a slight offset.
     * @related Used to determine if a floating point number is equal to zero as threshold for rounding errors
     * @related Used for the sgn() function to determine the sign of a double value. Different compilers
     * produce different results if no EPSILON is applied for the comparison!
     */
    constexpr double EPSILON_ZERO_OFFSET = 1e-14;

    /**
     * This relative EPSILON is utilized ONLY for testing purposes to compare intermediate values to
     * Tsoulis' reference implementation Fortran.
     * It is used in the {@link kdtree::util::almostEqualRelative} function.
     *
     * @note While in theory no difference at all is observed when compiling this program on Linux using GCC on x86_64,
     *  the intermediate values change when the program is compiled in different environments.
     *  Hence, this solves the flakiness of the tests when on different plattforms
     */
    constexpr double EPSILON_ALMOST_EQUAL = 1e-10;

    /**
     * The maximal allowed ULP distance utilized for FloatingPoint comparisons using the
     * {@link kdtree::util::almostEqualUlps} function.
     *
     * @see https://randomascii.wordpress.com/2012/02/25/comparing-floating-point-numbers-2012-edition/
     */
    constexpr int MAX_ULP_DISTANCE = 4;

    // ============================================================================
    // Spatial/Tree Constants
    // ============================================================================

    /**
     * Number of spatial dimensions the KDTree operates in. Defines the size of a {@link Vertex} and corresponds to the
     * number of elements of the {@link Direction} enum.
     */
    constexpr size_t DIMENSIONS = 3;

    /**
     * Maximum number of corners a shape may have: triangles in mesh mode, particles only have one.
     * The ray intersection (LeafNode) only knows these two cases anyway.
     */
    constexpr size_t MAX_SHAPE_CORNERS = 3;

    /**
     * Max number of corners of a shape after clipping it to a box (Sutherland-Hodgman). Every box face cuts off at
     * most one corner of a convex polygon and adds two, so each of the 2 * DIMENSIONS faces adds at most one.
     */
    constexpr size_t CLIPPED_POLYGON_CAPACITY = MAX_SHAPE_CORNERS + 2 * DIMENSIONS;

    /**
     * Maximum recursion depth for the KDTree. Used to limit the depth and size of the tree.
     */
    constexpr uint8_t MAX_RECURSION_DEPTH = 64;

    /**
     * Numerical tolerance for ray box intersections. Necessary to handle cases where the intersection ray is almost parallel to the split plane.
     */
    constexpr double EPSILON_NUMERICAL_TOLERANCE = 1e-9;

    /**
     * Maximum number of splits in a row on a path that leave the child on that path with all shapes of its parent,
     * after that the child becomes a leaf. Such splits only shrink the box. Useful ones are empty space cuts: the SAH
     * sweep only places planes on event coordinates, so an empty cut lands on the outermost event of one side and
     * snaps that box face onto the geometry, after one per face (2 * DIMENSIONS) the box is tight.
     * Without the cap the SAH (being scale invariant) happily keeps zooming into a vertex shared by a few triangles,
     * alternating empty cuts and cuts that only peel off straddling shapes, until MAX_RECURSION_DEPTH. This constant is used to avoid infinite loops.
     */
    constexpr size_t MAX_CONSECUTIVE_NON_REDUCING_SPLITS = 2 * DIMENSIONS;

    // ============================================================================
    // Plane Selection Algorithm Constants
    // ============================================================================

    /**
     * Constant that describes the cost of traversing the KDTree by one step. To avoid skewed trees when building the tree on particles, this cost has to be larger than SHAPE_INTERSECTION_COST.
     */
    constexpr double TRAVERSE_STEP_COST = 1.5;

    /**
     * Constant that describes the cost of intersecting a ray and a single object.
     */
    constexpr double SHAPE_INTERSECTION_COST = 1.0;
    /**
     * Minimum share of the node's extent along the split axis that the empty side of a split has to cover to get the
     * SAH's empty space bonus. Keeps the bonus for cutting off real empty space, not for slivers between the box face
     * and the closest shape (see PlaneSelectionAlgorithm::costForPlane).
     */
    constexpr double EMPTY_SPACE_BONUS_MIN_FRACTION = 0.05;
    /**
     * Relative difference below which two plane costs count as equal when picking the split plane, the tie is then
     * broken by the lower axis coordinate (see OptimalPlane::isPreferred). Way above the float noise of the SAH sums,
     * way below any real cost difference.
     */
    constexpr double COST_TIE_RELATIVE_TOLERANCE = 1e-12;

    /**
     * Threshold for the number of candidate vertices in a node below which SquaredPlane::findPlane
     * evaluates candidate planes sequentially instead of via OpenMP. Most tree nodes are small (near
     * the leaves), where the fixed cost of OMP dispatch - thread-team spin-up plus a heap-allocated
     * OptimalPlane and dedup set per thread - is not amortized by the small amount of work available.
     * Also sets the chunk count (vertexCount / threshold, capped at 4 * threads), so bigger values mean fewer chunks.
     */
    constexpr size_t SQUARED_PLANE_PARALLEL_THRESHOLD = 4;

    // ============================================================================
    // Ray-Geometry Intersection Constants
    // ============================================================================

    /**
     * Tolerance offset for ray-point intersection testing.
     * Used when intersecting rays with point geometry (spheres).
     */
    constexpr double EPSILON_RAY_POINT_OFFSET = 1e-2;

    /**
     * Tolerance offset for vertex containment checks in bounding boxes. The tolerance is interpreted as a fraction of the box's diagonal length. This is used to determine whether a vertex is considered to be contained within a bounding box, accounting for numerical inaccuracies and slight movements of vertices.
     * Used in needTreeRebuild() to check if vertices are within their expected bounding box.
     */
    constexpr double EPSILON_VERTEX_BOX_TOLERANCE = 0.1;

    /**
     * Threshold for the number of objects in a leaf node above which the ray intersection tests run in parallel via thrust::device (i.e. the OpenMP backend).
     * Below it a plain sequential loop is used.
     */
    constexpr size_t LEAF_THRUST_PARALLEL_THRESHOLD = 2048;

    /**
     * Number of straddling shapes above which LogNPlane re-clips them for the child boxes in parallel via thrust::device.
     * That's ~sqrt(n) shapes per node, so a handful for almost every node. Below the threshold it runs sequentially:
     * when the tree is built lazily (from the query loop, outside any parallel region) every node would otherwise
     * fork a full thread team for a few shapes, which made the lazy build slower than prebuildTree with more threads.
     */
    constexpr size_t CLIPPED_EVENTS_PARALLEL_THRESHOLD = 1024;

    /**
     * Max capacity (in events) LogNPlane keeps in its per thread scratch lists for splitting a node's events.
     * Smaller nodes reuse the lists instead of allocating two temp vectors per node. Bigger ones (the top levels)
     * still use them but hand the memory back afterwards, so a thread doesn't keep a root sized buffer forever.
     */
    constexpr size_t SCRATCH_EVENT_LIST_MAX_KEEP = size_t{1} << 16;

    /**
     * Number of shapes above which the initial PlaneEvent generation (clipping every shape to the node box) runs in
     * parallel via thrust::device. In practice that's the root of the Log build, which runs before the parallel build
     * starts and so is pure serial time in front of it. Deeper nodes already have events and never get here.
     */
    constexpr size_t EVENT_GENERATION_PARALLEL_THRESHOLD = 4096;

    /**
     * Depth from which prebuildTree builds a whole subtree serially inside one OpenMP task instead of spawning a task
     * per node. 2^12 subtree tasks are plenty for any thread count, a task per node of a big mesh mostly congests
     * the task queue.
     */
    constexpr size_t BUILD_TASK_DEPTH_CUTOFF = 12;

    /**
     * Number of shards (each with its own lock) the NodeRegister splits its leaf node list into. Every leaf registers
     * itself while building, with a single lock the build threads mostly queued up there. Each thread sticks to one
     * shard (handed out round-robin), so 16 keeps collisions rare up to ~16 threads without wasting memory per tree.
     */
    constexpr size_t LEAF_SHARD_COUNT = 16;


    // ============================================================================
    // TetgenAdapter Constants
    // ============================================================================

    /**
     * The default exception message for TetgenAdapter errors
     */
    constexpr char TETGEN_DEFAULT_EXCEPTION_MSG[] =
            "The mesh was not read because of an error in Tetgen! This could indicate several "
            "issues, e. g. issues with the node assignment like they appear if either no nodes were "
            "read in at all or if no assignment was possible.";

    /**
     * Geometry index used as a unique identifier in debugging contexts to trace a specific geometry object through the KDTree construction and intersection processes.
     */
    constexpr unsigned long GEOMETRY_INDEX = 2124;

    /**
     * Maximum exponent difference for floating point operations in container utilities
     */
    constexpr int MAX_EXPONENT_DIFFERENCE = 50;

}// namespace kdtree::constants
