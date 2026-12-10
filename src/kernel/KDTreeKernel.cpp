#include "KDTreeKernel.h"

#include <maya/MStatus.h>
#include <maya/MBoundingBox.h>
#include <maya/MMatrix.h>

#include <type_traits>
#include <vector>

namespace {
template <typename Fn>
inline bool callMayaOk(Fn&& fn)
{
    if constexpr (std::is_same_v<std::invoke_result_t<Fn>, MStatus>) {
        return fn() == MStatus::kSuccess;
    } else {
        fn();
        return true;
    }
}
} // namespace


std::vector<TriangleData> KDTreeKernel::extractTriangles(
    const MObject& meshObject,
    const MMatrix& offsetMatrix
    
) const {
    std::vector<TriangleData> triangles;

    MItMeshPolygon itPoly(meshObject);
    for(; !itPoly.isDone(); itPoly.next()) {

        int numTriangles = 0;
        if (!callMayaOk([&]() { return itPoly.numTriangles(numTriangles); }) || numTriangles <= 0) {
            continue;
        }

        for (int triangleId=0; triangleId < numTriangles; ++triangleId) {
            MPointArray points;
            MIntArray vertexList;
            if (!callMayaOk([&]() { return itPoly.getTriangle(triangleId, points, vertexList, MSpace::kObject); }) ||
                points.length() < 3) {
                continue;
            }
            TriangleData triangle(
                    itPoly.index(),
                    triangleId,
                    points[0] * offsetMatrix,
                    points[1] * offsetMatrix,
                    points[2] * offsetMatrix);

            triangles.push_back(triangle);
        }
    }
    
    return triangles;
}


MStatus KDTreeKernel::build(

    const MObject& meshObject,
    const MBoundingBox& bbox,
    const MMatrix& offsetMatrix

) {
    if (root) {
        clear(root);
        root = nullptr;
    }

    // 1. Extract triangles
    std::vector<TriangleData> triangles = extractTriangles(meshObject, offsetMatrix);
    if (triangles.empty()) {
        return MStatus::kSuccess;
    }

    // 2. Compute tight root bounding box enclosing all extracted triangles
    MBoundingBox actualBox;
    for (const auto& triangle : triangles) {
        actualBox.expand(triangle.bbox);
    }

    root = new KDTreeNode;
    root->boundingBox = actualBox;

    // 3. Insert triangles
    for (const auto& triangle : triangles) {
        insertTriangle(root, triangle, 0);
    }

    return MStatus::kSuccess;
}

void KDTreeKernel::insertTriangle(KDTreeNode* node, const TriangleData& triangle, int depth) {
    if (depth >= maxDepth) {
        node->triangles.push_back(triangle);
        return;
    }

    if (node->isLeaf()) {
        node->triangles.push_back(triangle);
        if (static_cast<int>(node->triangles.size()) > maxTrianglesPerLeaf) {
            if (node->boundingBox.width() > 0.0 ||
                node->boundingBox.height() > 0.0 ||
                node->boundingBox.depth() > 0.0) {
                splitNode(node);
            }
        }
        return;
    }

    const double triMin = triangle.bbox.min()[node->splitDimension];
    const double triMax = triangle.bbox.max()[node->splitDimension];
    if (triMax <= node->splitValue) {
        insertTriangle(node->left, triangle, depth + 1);
    } else if (triMin >= node->splitValue) {
        insertTriangle(node->right, triangle, depth + 1);
    } else {
        // Triangle spans the split plane; retain at this internal node
        node->triangles.push_back(triangle);
    }
}


void KDTreeKernel::splitNode(KDTreeNode* node) {

    // Select the longest axis as the split axis
    double xExtent = node->boundingBox.width();
    double yExtent = node->boundingBox.height();
    double zExtent = node->boundingBox.depth();

    if (xExtent > yExtent && xExtent > zExtent) {
        node->splitDimension = 0;
    } else if (yExtent > zExtent) {
        node->splitDimension = 1;
    } else {
        node->splitDimension = 2;
    }

    node->splitValue = (
        node->boundingBox.min()[node->splitDimension] +
        node->boundingBox.max()[node->splitDimension]
    ) * 0.5;

    node->left = new KDTreeNode;
    node->right = new KDTreeNode;

    setChildBoundingBoxes(node);

    // Move non-spanning triangles to child nodes; keep spanning triangles at this node
    std::vector<TriangleData> spanningTriangles;
    for (const auto& triangle : node->triangles) {
        const double triMin = triangle.bbox.min()[node->splitDimension];
        const double triMax = triangle.bbox.max()[node->splitDimension];
        if (triMax <= node->splitValue) {
            node->left->triangles.push_back(triangle);
        } else if (triMin >= node->splitValue) {
            node->right->triangles.push_back(triangle);
        } else {
            spanningTriangles.push_back(triangle);
        }
    }

    node->triangles.swap(spanningTriangles);
}


void KDTreeKernel::setChildBoundingBoxes(KDTreeNode* node) {

    MPoint lMin = node->boundingBox.min();
    MPoint lMax = node->boundingBox.max();
    MPoint rMin = node->boundingBox.min();
    MPoint rMax = node->boundingBox.max();

    lMax[node->splitDimension] = node->splitValue;
    rMin[node->splitDimension] = node->splitValue;

    node->left->boundingBox  = MBoundingBox(lMin, lMax);
    node->right->boundingBox = MBoundingBox(rMin, rMax);
}


static void intersectKernelTriangleRecursive(
        const TriangleData& triangle,
        const KDTreeNode* node,
        std::vector<TriangleData>& intersectedTriangles
) {
    if (!node || !intersectBoxBox(node->boundingBox, triangle.bbox)) {
        return;
    }

    // Check triangles stored at this node (both internal spanning triangles and leaf triangles)
    for (const auto& nodeTriangle : node->triangles) {
        if (intersectBoxBox(triangle.bbox, nodeTriangle.bbox) &&
            intersectTriangleTriangle(triangle, nodeTriangle)) {
            intersectedTriangles.push_back(nodeTriangle);
        }
    }

    if (!node->isLeaf()) {
        intersectKernelTriangleRecursive(triangle, node->left, intersectedTriangles);
        intersectKernelTriangleRecursive(triangle, node->right, intersectedTriangles);
    }
}


std::vector<TriangleData> KDTreeKernel::intersectKernelTriangle(
        const TriangleData& triangle
) const {
    std::vector<TriangleData> intersectedTriangles;
    intersectKernelTriangleRecursive(triangle, root, intersectedTriangles);
    return intersectedTriangles;
}


static void intersectKDNodeTrisWithSubtree(
        const KDTreeNode* nodeA,
        const KDTreeNode* subtreeB,
        bool swapAB,
        std::vector<TriangleData>& outA,
        std::vector<TriangleData>& outB
) {
    if (!nodeA || !subtreeB || nodeA->triangles.empty()) {
        return;
    }
    if (!intersectBoxBox(nodeA->boundingBox, subtreeB->boundingBox)) {
        return;
    }

    for (const auto& triA : nodeA->triangles) {
        if (!intersectBoxBox(triA.bbox, subtreeB->boundingBox)) {
            continue;
        }
        for (const auto& triB : subtreeB->triangles) {
            if (intersectBoxBox(triA.bbox, triB.bbox) &&
                intersectTriangleTriangle(triA, triB)) {
                if (!swapAB) {
                    outA.push_back(triA);
                    outB.push_back(triB);
                } else {
                    outA.push_back(triB);
                    outB.push_back(triA);
                }
            }
        }
    }

    if (!subtreeB->isLeaf()) {
        intersectKDNodeTrisWithSubtree(nodeA, subtreeB->left, swapAB, outA, outB);
        intersectKDNodeTrisWithSubtree(nodeA, subtreeB->right, swapAB, outA, outB);
    }
}


static void intersectKDNodesRecursive(
        const KDTreeNode* nodeA,
        const KDTreeNode* nodeB,
        std::vector<TriangleData>& outA,
        std::vector<TriangleData>& outB
) {
    if (!nodeA || !nodeB) {
        return;
    }
    if (!intersectBoxBox(nodeA->boundingBox, nodeB->boundingBox)) {
        return;
    }

    // 1. Test triangles stored directly at (nodeA, nodeB)
    for (const auto& triA : nodeA->triangles) {
        if (!intersectBoxBox(triA.bbox, nodeB->boundingBox)) {
            continue;
        }
        for (const auto& triB : nodeB->triangles) {
            if (intersectBoxBox(triA.bbox, triB.bbox) &&
                intersectTriangleTriangle(triA, triB)) {
                outA.push_back(triA);
                outB.push_back(triB);
            }
        }
    }

    // 2. Test nodeA's own triangles against all descendants of nodeB
    if (!nodeB->isLeaf() && !nodeA->triangles.empty()) {
        intersectKDNodeTrisWithSubtree(nodeA, nodeB->left, false, outA, outB);
        intersectKDNodeTrisWithSubtree(nodeA, nodeB->right, false, outA, outB);
    }

    // 3. Test nodeB's own triangles against all descendants of nodeA
    if (!nodeA->isLeaf() && !nodeB->triangles.empty()) {
        intersectKDNodeTrisWithSubtree(nodeB, nodeA->left, true, outA, outB);
        intersectKDNodeTrisWithSubtree(nodeB, nodeA->right, true, outA, outB);
    }

    // 4. Recurse on child-child pairs
    if (!nodeA->isLeaf() && !nodeB->isLeaf()) {
        intersectKDNodesRecursive(nodeA->left, nodeB->left, outA, outB);
        intersectKDNodesRecursive(nodeA->left, nodeB->right, outA, outB);
        intersectKDNodesRecursive(nodeA->right, nodeB->left, outA, outB);
        intersectKDNodesRecursive(nodeA->right, nodeB->right, outA, outB);
    }
}


K2KIntersection KDTreeKernel::intersectKernelKernel(
        SpatialDivisionKernel& otherKernel
) const {
    std::vector<TriangleData> intersectedTrianglesA;
    std::vector<TriangleData> intersectedTrianglesB;

    KDTreeKernel* other = dynamic_cast<KDTreeKernel*>(&otherKernel);
    if (!other || !this->root || !other->root) {
        return std::make_pair(intersectedTrianglesA, intersectedTrianglesB);
    }

    intersectKDNodesRecursive(this->root, other->root, intersectedTrianglesA, intersectedTrianglesB);

    return std::make_pair(intersectedTrianglesA, intersectedTrianglesB);
}


void KDTreeKernel::clear(KDTreeNode* node) {
    if (node->left) {
        clear(node->left);
    }
    if (node->right) {
        clear(node->right);
    }
    delete node;
}
