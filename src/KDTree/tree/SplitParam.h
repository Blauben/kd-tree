#pragma once

#include "KDTree/model/Box.h"
#include "KDTree/model/GeometryObject.h"
#include "KDTree/model/PlaneEvent.h"
#include "KDTree/tree/NodeRegister.h"

#include "KDTree/tree/KdDefinitions.h"

#include <optional>

namespace kdtree {
    //forward declaration
    class PlaneSelectionAlgorithm;

    /**
     * Helper struct to bundle important parameters required for splitting a KDTree node for better readability.
     */
    struct SplitParam {
        /**
         * The geometry objects (particles or shapes) that the KDTree clusters.
         */
        const std::vector<GeometryObject> &geometryObjects;

        /**
         * Either an index list of shapes that are included in the current bounding box of the KDTree or a list of PlaneEvents containing the information about thr bound shapes. Important when building deeper levels of a KDTree.
         */
        std::variant<ObjectIndexVector, PlaneEventVector> boundObjects;
        /**
         * The current bounding box that should be divided further by the KDTree.
         */
        Box boundingBox;
        /**
         * The direction in which the current bounding box should be divided by further.
         * Refer to {@link Plane} on how to interpret the Direction.
         */
        mutable Direction splitDirection;
        /**
         * The algorithm used to create new child TreeNodes after splitting the parent.
         */
        //not const on purpose: a const shared_ptr can't be moved, so every SplitParam move bumped the one refcount
        //all nodes share. with many build threads that cache line ping-pongs like crazy
        std::shared_ptr<PlaneSelectionAlgorithm> planeSelectionStrategy;

        /**
         * The NodeRegister object located in the KDTree that is used to register and track node behavior throughout the tree.
         */
        NodeRegister &nodeRegister;

        /**
        * This flag indicates whether particles or geometric shapes (i.e. triangles) are clustered by the tree.
        */
        const bool particleMode;

        /**
         * Depth of the node built from these parameters, 0 for the root. Tracked explicitly since node ids are just
         * handed out in creation order and say nothing about the depth.
         */
        size_t depth{0};

        /**
         * Number of splits in a row directly above the node built from these parameters that handed this path all
         * shapes of the parent, i.e. only shrank the box (empty space cuts, or cuts where the other child got a subset
         * of straddling shapes). Reset by every split that reduces the shapes on this path.
         * See {@link constants::MAX_CONSECUTIVE_NON_REDUCING_SPLITS}.
         */
        size_t nonReducingSplitChain{0};

        /**
         * Number of distinct objects in boundObjects, if somebody already counted them. For PlaneEvents counting is a
         * full pass over the list, and the parent factory, the node's factory and findPlane all needed it.
         * Has to match boundObjects, so reset it when swapping in a different object set.
         */
        std::optional<size_t> knownObjectCount{};

        /**
         * Number of distinct objects in boundObjects, the cached one if known. See {@link knownObjectCount}.
         */
        [[nodiscard]] size_t objectCount() const;

        /**
         * Constructor that initializes all fields. Intended for the use with std::make_unique. See {@link SplitParam} fields for further information.
         *
         */
        SplitParam(const std::vector<GeometryObject> &geometryObjects, const Box &boundingBox,
                   const Direction splitDirection,
                   const std::shared_ptr<PlaneSelectionAlgorithm> &planeSelectionStrategy, NodeRegister &nodeRegister, bool particleMode);

        /**
         * Constructor manually initializing boundObjects, used for testing and for building child nodes
         * (by value, so the child's shape list can be moved in instead of copied).
         */
        SplitParam(const std::vector<GeometryObject> &geometryObjects,
                   std::variant<ObjectIndexVector, PlaneEventVector> boundObjects, const Box &boundingBox,
                   const Direction splitDirection,
                   const std::shared_ptr<PlaneSelectionAlgorithm> &planeSelectionStrategy, NodeRegister &nodeRegister, bool particleMode);
    };
}// namespace kdtree
