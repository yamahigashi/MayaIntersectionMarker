#include "OctreeKernel.h"

#include <maya/MMatrix.h>
#include <maya/MFnMesh.h>
#include <maya/MFnDagNode.h>
#include <maya/MItMeshPolygon.h>
#include <maya/MBoundingBox.h>
#include <maya/MPoint.h>
#include <maya/MPointArray.h>
#include <maya/MIntArray.h>
#include <maya/MGlobal.h>
#include <maya/MStatus.h>

#include <queue>
#include <type_traits>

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


MStatus OctreeKernel::build(const MObject& meshObject, const MBoundingBox& bbox, const MMatrix& offsetMatrix)
{
    // Clear previous data if exists
    if (root != nullptr) {
        clear(root);
        root = nullptr;
    }

    // Collect all transformed triangles and compute an enclosing root bounding box
    std::vector<TriangleData> triangles;
    MBoundingBox actualBox;
    MItMeshPolygon itPoly(meshObject);
    for (; !itPoly.isDone(); itPoly.next()) {

        int numTriangles = 0;
        if (!callMayaOk([&]() { return itPoly.numTriangles(numTriangles); }) || numTriangles <= 0) {
            continue;
        }

        for (int i = 0; i < numTriangles; ++i) {

            MPointArray points;
            MIntArray vertexList;
            if (!callMayaOk([&]() { return itPoly.getTriangle(i, points, vertexList, MSpace::kObject); }) ||
                points.length() < 3) {
                continue;
            }

            MPoint p0 = points[0] * offsetMatrix;
            MPoint p1 = points[1] * offsetMatrix;
            MPoint p2 = points[2] * offsetMatrix;

            TriangleData triangle(itPoly.index(), i, p0, p1, p2);
            actualBox.expand(triangle.bbox);
            triangles.push_back(triangle);
        }
    }

    if (triangles.empty()) {
        return MStatus::kSuccess;
    }

    root = new OctreeNode;
    root->boundingBox = actualBox;

    for (const TriangleData& triangle : triangles) {
        insertTriangle(root, triangle, 0);
    }

    return MStatus::kSuccess;
}


int MAX_TRIANGLES_PER_NODE = 10;
int MAX_DEPTH = 32;

void OctreeKernel::insertTriangle(OctreeNode* node, const TriangleData& triangle, int depth)
{
    if (depth >= MAX_DEPTH) {
        node->triangles.push_back(triangle);
        return;
    }

    if (node->isLeaf()) {
        node->triangles.push_back(triangle);
        if (static_cast<int>(node->triangles.size()) > MAX_TRIANGLES_PER_NODE) {
            if (node->boundingBox.width() > 0.0 ||
                node->boundingBox.height() > 0.0 ||
                node->boundingBox.depth() > 0.0) {
                splitNode(node);
            }
        }
    } else {
        // Insert into a child only if the triangle's bbox overlaps strictly one child;
        // spanning triangles stay in this internal node so they are never dropped or duplicated.
        int overlapCount = 0;
        int singleChild = -1;
        for (int i = 0; i < 8; ++i) {
            if (node->children[i] != nullptr &&
                intersectBoxBox(node->children[i]->boundingBox, triangle.bbox)) {
                ++overlapCount;
                singleChild = i;
                if (overlapCount > 1) {
                    break;
                }
            }
        }

        if (overlapCount == 1) {
            insertTriangle(node->children[singleChild], triangle, depth + 1);
        } else {
            node->triangles.push_back(triangle);
        }
    }
}


void OctreeKernel::splitNode(OctreeNode* node)
{
    // Calculate new bounding boxes for child nodes
    MPoint center = node->boundingBox.center();
    MPoint min = node->boundingBox.min();
    MPoint max = node->boundingBox.max();
    
    // Create new bounding boxes
    MBoundingBox boxes[8];
    boxes[0] = MBoundingBox(min, center);
    boxes[1] = MBoundingBox(MPoint(center.x, min.y, min.z), MPoint(max.x, center.y, center.z));
    boxes[2] = MBoundingBox(MPoint(center.x, min.y, center.z), MPoint(max.x, center.y, max.z));
    boxes[3] = MBoundingBox(MPoint(min.x, min.y, center.z), MPoint(center.x, center.y, max.z));
    boxes[4] = MBoundingBox(MPoint(min.x, center.y, min.z), MPoint(center.x, max.y, center.z));
    boxes[5] = MBoundingBox(MPoint(center.x, center.y, min.z), MPoint(max.x, max.y, center.z));
    boxes[6] = MBoundingBox(center, max);
    boxes[7] = MBoundingBox(MPoint(min.x, center.y, center.z), MPoint(center.x, max.y, max.z));

    // Create child nodes
    for (int i = 0; i < 8; ++i) {
        node->children[i] = new OctreeNode();
        node->children[i]->boundingBox = boxes[i];
    }

    // Move non-spanning triangles to child nodes; keep spanning triangles in current node
    std::vector<TriangleData> spanningTriangles;
    for (const TriangleData& triangle : node->triangles) {
        int overlapCount = 0;
        int singleChild = -1;
        for (int i = 0; i < 8; ++i) {
            if (intersectBoxBox(boxes[i], triangle.bbox)) {
                ++overlapCount;
                singleChild = i;
                if (overlapCount > 1) {
                    break;
                }
            }
        }

        if (overlapCount == 1) {
            node->children[singleChild]->triangles.push_back(triangle);
        } else {
            spanningTriangles.push_back(triangle);
        }
    }

    node->triangles.swap(spanningTriangles);
}


std::vector<TriangleData> OctreeKernel::intersectKernelTriangle(const TriangleData& incomingTri) const
{
    std::vector<TriangleData> intersectedTriangles;
    std::queue<OctreeNode*> nodesToCheck;
    
    if (root != nullptr) {
        nodesToCheck.push(root);
    }

    while (!nodesToCheck.empty()) {
        OctreeNode* currentNode = nodesToCheck.front();
        nodesToCheck.pop();

        if (intersectBoxBox(currentNode->boundingBox, incomingTri.bbox)) {
            // Check triangles stored at this node (both internal spanning triangles and leaf triangles)
            for (const TriangleData& ourTri : currentNode->triangles) {
                if (intersectBoxBox(ourTri.bbox, incomingTri.bbox) &&
                    intersectTriangleTriangle(ourTri, incomingTri)) {
                    intersectedTriangles.push_back(ourTri);
                }
            }

            if (!currentNode->isLeaf()) {
                for (int i = 0; i < 8; ++i) {
                    if (currentNode->children[i] != nullptr) {
                        nodesToCheck.push(currentNode->children[i]);
                    }
                }
            }
        }
    }

    return intersectedTriangles;
}


void OctreeKernel::clear(OctreeNode* node)
{
    if (node != nullptr) {
        // Recursively delete child nodes
        for (int i = 0; i < 8; ++i) {
            if (node->children[i] != nullptr) {
                clear(node->children[i]);
            }
        }

        // Delete the node itself
        delete node;
    }
}


static void intersectOctreeNodeTrisWithSubtree(
        const OctreeNode* nodeA,
        const OctreeNode* subtreeB,
        bool swapAB,
        std::vector<TriangleData>& outA,
        std::vector<TriangleData>& outB
) {
    if (!nodeA || !subtreeB || nodeA->triangles.empty()) {
        return;
    }
    if (!nodeA->boundingBox.intersects(subtreeB->boundingBox)) {
        return;
    }

    for (const TriangleData& triA : nodeA->triangles) {
        if (!intersectBoxBox(triA.bbox, subtreeB->boundingBox)) {
            continue;
        }
        for (const TriangleData& triB : subtreeB->triangles) {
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
        for (int j = 0; j < 8; ++j) {
            if (subtreeB->children[j] != nullptr) {
                intersectOctreeNodeTrisWithSubtree(nodeA, subtreeB->children[j], swapAB, outA, outB);
            }
        }
    }
}


static void intersectOctreeNodesRecursive(
        const OctreeNode* nodeA,
        const OctreeNode* nodeB,
        std::vector<TriangleData>& outA,
        std::vector<TriangleData>& outB
) {
    if (!nodeA || !nodeB) {
        return;
    }
    if (!nodeA->boundingBox.intersects(nodeB->boundingBox)) {
        return;
    }

    // 1. Test triangles stored directly at (nodeA, nodeB)
    for (const TriangleData& triA : nodeA->triangles) {
        if (!intersectBoxBox(triA.bbox, nodeB->boundingBox)) {
            continue;
        }
        for (const TriangleData& triB : nodeB->triangles) {
            if (intersectBoxBox(triA.bbox, triB.bbox) &&
                intersectTriangleTriangle(triA, triB)) {
                outA.push_back(triA);
                outB.push_back(triB);
            }
        }
    }

    // 2. Test nodeA's own triangles against all descendants of nodeB
    if (!nodeB->isLeaf() && !nodeA->triangles.empty()) {
        for (int j = 0; j < 8; ++j) {
            if (nodeB->children[j] != nullptr) {
                intersectOctreeNodeTrisWithSubtree(nodeA, nodeB->children[j], false, outA, outB);
            }
        }
    }

    // 3. Test nodeB's own triangles against all descendants of nodeA
    if (!nodeA->isLeaf() && !nodeB->triangles.empty()) {
        for (int i = 0; i < 8; ++i) {
            if (nodeA->children[i] != nullptr) {
                intersectOctreeNodeTrisWithSubtree(nodeB, nodeA->children[i], true, outA, outB);
            }
        }
    }

    // 4. Recurse on child-child pairs
    if (!nodeA->isLeaf() && !nodeB->isLeaf()) {
        for (int i = 0; i < 8; ++i) {
            if (nodeA->children[i] == nullptr) continue;
            for (int j = 0; j < 8; ++j) {
                if (nodeB->children[j] != nullptr) {
                    intersectOctreeNodesRecursive(nodeA->children[i], nodeB->children[j], outA, outB);
                }
            }
        }
    }
}


K2KIntersection OctreeKernel::intersectKernelKernel(
    SpatialDivisionKernel& otherKernel
) const {

    std::vector<TriangleData> intersectedTrianglesA;
    std::vector<TriangleData> intersectedTrianglesB;

    OctreeKernel* other = dynamic_cast<OctreeKernel*>(&otherKernel);
    if (other == nullptr) {
        MGlobal::displayError("Cannot intersect octree with other kernel type!");
        return std::make_pair(intersectedTrianglesA, intersectedTrianglesB);
    }

    if (!this->root || !other->root) {
        return std::make_pair(intersectedTrianglesA, intersectedTrianglesB);
    }

    intersectOctreeNodesRecursive(this->root, other->root, intersectedTrianglesA, intersectedTrianglesB);

    return std::make_pair(intersectedTrianglesA, intersectedTrianglesB);
}
