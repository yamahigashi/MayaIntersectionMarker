#pragma once

#include "../SpatialDivisionKernel.h"
#include "../utility.h"

#include <maya/MPoint.h>
#include <maya/MStatus.h>
#include <maya/MMatrix.h>
#include <maya/MBoundingBox.h>

#include <embree4/rtcore.h>
#include <embree4/rtcore_geometry.h>
#include <embree4/rtcore_scene.h>

#include <cassert>
#include <cstdint>

struct InnerNode;
struct LeafNode;

struct Node
{
    virtual  InnerNode* branch() { return nullptr; }
    virtual   LeafNode* leaf()   { return nullptr; }
    virtual       bool  isLeaf()   { return false; }

             InnerNode* parent() { return nullptr; }
};


struct NodePair
{
    Node* nodeA;
    Node* nodeB;
};


struct InnerNode : public Node
{
    MBoundingBox bounds[2];
    Node* children[2];
    bool  isLeaf()   { return false; }

    InnerNode() {
        bounds[0] = bounds[1] = MBoundingBox();
        children[0] = children[1] = nullptr;
    }

    static void* create (RTCThreadLocalAllocator alloc, unsigned int numChildren, void* userPtr)
    {
        assert(numChildren == 2);
        void* ptr = rtcThreadLocalAlloc(alloc, sizeof(InnerNode), 16);

        Node *node = new (ptr) InnerNode;
        return (void *)node;
    }

    static void  setChildren (void* nodePtr, void** childPtr, unsigned int numChildren, void* userPtr)
    {
        assert(numChildren == 2);
        for (size_t i=0; i<2; i++) {
            ((InnerNode*)nodePtr)->children[i] = (Node*) childPtr[i];
        }
    }

    static void  setBounds (void* nodePtr, const RTCBounds** bounds, unsigned int numChildren, void* userPtr)
    {
        assert(numChildren == 2);
        for (size_t i=0; i<2; i++) {
            MBoundingBox box(
                MPoint(bounds[i]->lower_x, bounds[i]->lower_y, bounds[i]->lower_z),
                MPoint(bounds[i]->upper_x, bounds[i]->upper_y, bounds[i]->upper_z)
            );
            ((InnerNode*)nodePtr)->bounds[i] = box;
        }
    }

    InnerNode *branch() { return this; }
};

struct LeafNode : public Node
{
    unsigned* ids;
    size_t numPrims;
    MBoundingBox bounds;
    bool  isLeaf()   { return true; }

    LeafNode (unsigned* ids, size_t numPrims, const MBoundingBox& bounds)
        : ids(ids), numPrims(numPrims), bounds(bounds) {}

    static void* create (RTCThreadLocalAllocator alloc, const RTCBuildPrimitive* prims, size_t numPrims, void* userPtr)
    {
        assert(numPrims > 0);
        void* ptr = rtcThreadLocalAlloc(alloc, sizeof(LeafNode), 16);
        unsigned* idArray = (unsigned*)rtcThreadLocalAlloc(alloc, sizeof(unsigned) * numPrims, 16);

        MBoundingBox box;
        for (size_t i = 0; i < numPrims; ++i) {
            idArray[i] = prims[i].primID;
            box.expand(MPoint(prims[i].lower_x, prims[i].lower_y, prims[i].lower_z));
            box.expand(MPoint(prims[i].upper_x, prims[i].upper_y, prims[i].upper_z));
        }

        Node *node = new (ptr) LeafNode(idArray, numPrims, box);
        return (void *)node;
    }

    LeafNode *leaf() { return this; }
};


using IDMapper = std::vector<std::pair<int, int>>;
using TriangleStorage = std::vector<TriangleData>;
class EmbreeKernel : public SpatialDivisionKernel
{
public:
    ~EmbreeKernel() override
    {
        if (this->bvh) {
            rtcReleaseBVH(this->bvh);
        }
        if (this->device) {
            rtcReleaseDevice(this->device);
        }
    }


                      MStatus build(const MObject& meshObject, const MBoundingBox& bbox, const MMatrix& offsetMatrix) override;
    std::vector<TriangleData> intersectKernelTriangle(const TriangleData& triangle) const override;
              K2KIntersection intersectKernelKernel(SpatialDivisionKernel& otherKernel) const override;

private:
         RTCBVH bvh = nullptr;
      RTCDevice device = nullptr;
           Node *root = nullptr;
            int bvhDepth = 0;
TriangleStorage triangles;

};
