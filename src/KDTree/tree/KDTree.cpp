#include "KDTree/tree/KDTree.h"

namespace kdtree {

    namespace {

        //plain recursion for the subtrees below the task cutoff. raw pointers: the root held by prebuildTree keeps all alive
        void buildSubtreeSerial(TreeNode *treeNode) {
            if (treeNode->isLeaf()) {
                return;
            }
            auto *splitNode = static_cast<SplitNode *>(treeNode);
            buildSubtreeSerial(splitNode->getChildNodeRaw(0));
            buildSubtreeSerial(splitNode->getChildNodeRaw(1));
        }

        void buildChildNodes(TreeNode *treeNode) {
            if (treeNode->isLeaf()) {
                return;
            }
            //deep down a task per node is mostly queue traffic, the top levels already make plenty of tasks
            if (treeNode->depth >= constants::BUILD_TASK_DEPTH_CUTOFF) {
                buildSubtreeSerial(treeNode);
                return;
            }
            auto *splitNode = static_cast<SplitNode *>(treeNode);
#pragma omp task firstprivate(splitNode)
            {
                buildChildNodes(splitNode->getChildNodeRaw(0));
            }
#pragma omp task firstprivate(splitNode)
            {
                buildChildNodes(splitNode->getChildNodeRaw(1));
            }
        }
    }// namespace

    //on initialization of the tree a single bounding box which includes all the geometry objects is generated. Both the list of included objects and the parameters of the box are written to the split parameters
    KDTree::KDTree(const std::vector<Vertex> &vertices, const std::vector<IndexVector> &shapes,
                   const PlaneSelectionAlgorithm::Algorithm algorithm, const bool copyVertices, const bool particleMode)
        : _algorithm{algorithm}, _particleMode{particleMode} {
        LOG_DEBUG("KDTree: Start initialization");
        if (copyVertices) {
            _vertices = std::make_shared<std::vector<VertexHandle>>(vertices.begin(), vertices.end());
        } else {
            _vertices = std::make_shared<std::vector<VertexHandle>>();
            _vertices->reserve(vertices.size());
            std::for_each(vertices.begin(), vertices.end(), [this, copyVertices](const Vertex &vertex) {
                _vertices->emplace_back(&vertex);
            });
        }
        _geometryObjects.reserve(shapes.size());
        //transform shape indices to GeometryObjects
        std::ranges::for_each(shapes.cbegin(), shapes.cend(), [this, objectIndex = size_t{0}](const IndexVector &vertexIndices) mutable {
            _geometryObjects.emplace_back(vertexIndices, objectIndex++, _vertices);
        });
        _splitParam = std::make_unique<SplitParam>(_geometryObjects, Box::getBoundingBox(*_vertices), Direction::X,
                                                   PlaneSelectionAlgorithmFactory::create(algorithm), nodeRegister, particleMode);
        LOG_DEBUG("KDTree: Construction complete, split parameters initialized");
        // flush the logger so that the messages are picked up by test cases that check for log output during tree construction
        KDTreeLogger::defaultLogger().getLogger()->flush();
    }

    KDTree::KDTree(const std::vector<Vertex> &particles, const PlaneSelectionAlgorithm::Algorithm algorithm, const bool copyVertices)
        : KDTree{
                  particles,
                  [&particles] {
                      //each particle is represented by a single vertex, so each shape only contains one vertex index
                      std::vector<IndexVector> shapes{};
                      shapes.reserve(particles.size());
                      for (size_t index = 0; index < particles.size(); index++) {
                          shapes.emplace_back(1, index);
                      }
                      return shapes;
                  }(),
                  algorithm, copyVertices, true} {
        LOG_DEBUG("KDTree: Constructed from particles");
    }

    KDTree::KDTree(std::tuple<std::vector<Vertex>, std::vector<IndexVector>> polySource,
                   const PlaneSelectionAlgorithm::Algorithm algorithm)
        : KDTree(std::get<0>(polySource), std::get<1>(polySource), algorithm) {
    }


    KDTree::KDTree(const std::string &nodeFilePath, const std::string &faceFilePath, const PlaneSelectionAlgorithm::Algorithm algorithm)
        : KDTree(TetgenAdapter{{nodeFilePath, faceFilePath}}.getPolyhedralSource(), algorithm) {
        LOG_DEBUG("KDTree: Data fetched from node and face file paths");
    }

    void KDTree::rebuildTree() {
        std::lock_guard lock(this->_rootNodeCreationMutex);
        this->_rootNodeCreated.store(false, std::memory_order_relaxed);//re-arm the lazy-build gate for the next getRootNode() call
        this->_rootNode.reset();                                       //reset the root node to allow rebuilding the tree
        nodeRegister.clearLeafNodes();
        nodeRegister.nodeIdCounter.store(0, std::memory_order_relaxed);//fresh tree, fresh ids
        // since splitParam are moved once the previous tree is built, they have to regenerated here
        _splitParam = std::make_unique<SplitParam>(_geometryObjects, Box::getBoundingBox(*_vertices), Direction::X,
                                                   PlaneSelectionAlgorithmFactory::create(_algorithm), nodeRegister, _particleMode);
    }

    std::shared_ptr<TreeNode> KDTree::getRootNode() {
        LOG_DEBUG("KDTree: getRootNode called");
        if (!this->_rootNodeCreated.load(std::memory_order_acquire)) {
            std::lock_guard lock(this->_rootNodeCreationMutex);
            if (!this->_rootNodeCreated.load(std::memory_order_relaxed)) {
                LOG_DEBUG("KDTree: Root node is null, creating root node");
                this->_rootNode = TreeNodeFactory::createTreeNode(*_splitParam);
                this->_rootNodeCreated.store(true, std::memory_order_release);
            } else {
                LOG_DEBUG("KDTree: Root node already created by another thread in the meantime, returning existing node");
            }
        } else {
            LOG_DEBUG("KDTree: Root node already created, returning existing node");
        }
        return this->_rootNode;
    }

    size_t KDTree::countIntersections(const Vertex &origin, const Vertex &ray) {
        //it's possible that a single intersection point is on the edge between two shapes. The point would be counted twice if the intersection points were not documented -> use of std::set
        LOG_DEBUG("KDTree: Counting intersections");
        //it's possible that a single intersection point is on the edge between two triangles. The point would be counted twice if the intersection points were not documented -> use of std::set
        std::set<Vertex> set{};
        this->getIntersections(origin, ray, set);
        LOG_DEBUG("KDTree: Intersections counted: " + std::to_string(set.size()));
        return set.size();
    }

    void KDTree::getIntersections(const Vertex &origin, const Vertex &ray, std::set<Vertex> &intersections) {
        LOG_DEBUG("KDTree: getIntersections called");
        //holding the root keeps the whole tree alive (also against a concurrent rebuild), so raw pointers below are fine
        const std::shared_ptr<TreeNode> root = getRootNode();
        //calculate inverse ray direction
        const Vertex inverseRay{1. / ray[0], 1. / ray[1], 1. / ray[2]};
        //iterative depth first walk on a fixed stack: no heap, no refcounting, no RTTI per node.
        //each popped split pushes at most 2 children one level deeper, so it never holds more than 2 * constants::MAX_RECURSION_DEPTH + 2 nodes
        std::array<TreeNode *, 2 * constants::MAX_RECURSION_DEPTH + 2> stack;
        size_t top = 0;
        stack[top++] = root.get();
        while (top > 0) {
            TreeNode *node = stack[--top];
            //if node is leaf then perform intersections with the shapes contained
            if (node->isLeaf()) {
                LOG_DEBUG("KDTree: LeafNode with nodeId ", std::to_string(node->nodeId), " encountered in getIntersections");
                static_cast<LeafNode *>(node)->getIntersections(origin, ray, intersections);
                continue;
            }
            //SplitNode: push the children whose boxes the ray hits, reversed so the lesser one is walked first
            LOG_DEBUG("KDTree: SplitNode with nodeId ", std::to_string(node->nodeId), " encountered in getIntersections");
            auto *split = static_cast<SplitNode *>(node);
            std::array<size_t, 2> childIndices{};
            const size_t count = split->childIndicesForIntersection(origin, ray, inverseRay, childIndices);
            for (size_t i = count; i-- > 0;) {
                stack[top++] = split->getChildNodeRaw(childIndices[i]);
            }
        }
        LOG_DEBUG("KDTree: getIntersections finished");
    }

    KDTree &KDTree::prebuildTree() {
        LOG_DEBUG("KDTree: prebuildTree called");
        //root split outside the parallel region, otherwise its inner parallel loops are nested and get a team of 1.
        //it's the most expensive split and would run on a single thread while the rest of the team idles.
        const auto rootNode = getRootNode();
#pragma omp parallel
        {
#pragma omp single
            {
                buildChildNodes(rootNode.get());
            }
        }
        LOG_DEBUG("KDTree: prebuildTree finished");
        return *this;
    }

    std::pair<std::vector<GeometryObject>::iterator, std::vector<GeometryObject>::iterator>
    KDTree::geometryIterator() {
        return {_geometryObjects.begin(), _geometryObjects.end()};
    }

    std::pair<PlaneIterator, PlaneIterator> KDTree::planeIterator() {
        PlaneIterator begin{};
        std::shared_ptr<SplitNode> splitNode;
        // check whether the root node exists and if it's a SplitNode -> only then can there be planes to be iterated over
        if (getRootNode() != nullptr && (splitNode = std::dynamic_pointer_cast<SplitNode>(getRootNode())) != nullptr) {
            begin = PlaneIterator(splitNode);
        }
        return {begin, PlaneIterator{}};
    }

    bool KDTree::rebuildTreeIfNeeded() {
        const bool rebuildTree = nodeRegister.anyLeafNode([](LeafNode &leafNode) {
            return leafNode.needTreeRebuild();
        });
        if (!rebuildTree) {
            return false;
        }
        LOG_DEBUG("KDTree: Rebuild needed due to vertex movement outside leaf node bounding box. Rebuilding tree...");
        this->rebuildTree();
        return true;
    }

    std::ostream &operator<<(std::ostream &os, const KDTree &kdTree) {
        os << to_string(kdTree);
        return os;
    }

    std::string to_string(const KDTree &kdTree) {
        std::ostringstream os{};
        if (kdTree._rootNode != nullptr) {
            os << *kdTree._rootNode;
        } else {
            os << "KDTree rootNode is empty!";
        }
        return os.str();
    }
}// namespace kdtree
