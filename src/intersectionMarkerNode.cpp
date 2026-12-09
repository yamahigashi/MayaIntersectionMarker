/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/

#include "utility.h"

#include "intersectionMarkerNode.h"
#include "intersectionMarkerData.h"

#include "kernel/KDTreeKernel.h"
#include "kernel/EmbreeKernel.h"
#include "kernel/OctreeKernel.h"

#include <omp.h>
#include <string>
#include <unordered_set>

#include <maya/MDagPath.h>
#include <maya/MDataBlock.h>
#include <maya/MFnData.h>
#include <maya/MIntArray.h>
#include <maya/MItMeshPolygon.h>
#include <maya/MPointArray.h>
#include <maya/MFnIntArrayData.h>
#include <maya/MFnMesh.h>
#include <maya/MFnNumericAttribute.h>
#include <maya/MFnEnumAttribute.h>
#include <maya/MFnNumericData.h>
#include <maya/MFnTypedAttribute.h>
#include <maya/MFnMatrixAttribute.h>
#include <maya/MFnMatrixData.h>
#include <maya/MGlobal.h>
#include <maya/MPlug.h>
#include <maya/MPxNode.h>
#include <maya/MStatus.h>
#include <maya/MPxLocatorNode.h>
#include <maya/MObject.h>
#include <maya/MMatrix.h>
#include <maya/MVector.h>
#include <maya/MDGModifier.h>
#include <maya/MEvaluationNode.h>

// Viewport 2.0
#include <maya/MPxDrawOverride.h>


MObject IntersectionMarkerNode::meshA;
MObject IntersectionMarkerNode::meshB;
MObject IntersectionMarkerNode::smoothMeshA;
MObject IntersectionMarkerNode::smoothMeshB;
MObject IntersectionMarkerNode::offsetMatrixA;
MObject IntersectionMarkerNode::offsetMatrixB;
MObject IntersectionMarkerNode::restIntersected;

MObject IntersectionMarkerNode::vertexChecksumA;
MObject IntersectionMarkerNode::vertexChecksumB;
MObject IntersectionMarkerNode::showMeshA;
MObject IntersectionMarkerNode::showMeshB;
MObject IntersectionMarkerNode::kernelType;
MObject IntersectionMarkerNode::collisionMode;

MObject IntersectionMarkerNode::smoothModeA;
MObject IntersectionMarkerNode::smoothModeB;
MObject IntersectionMarkerNode::smoothLevelA;
MObject IntersectionMarkerNode::smoothLevelB;

MObject IntersectionMarkerNode::outputIntersected;
CacheType IntersectionMarkerNode::cache(CACHE_SIZE);

IntersectionMarkerNode::IntersectionMarkerNode() {}
IntersectionMarkerNode::~IntersectionMarkerNode() {}

void* IntersectionMarkerNode::creator()
{
    return new IntersectionMarkerNode();
}

void IntersectionMarkerNode::postConstructor() {
    setExistWithoutInConnections(false);
}



MStatus IntersectionMarkerNode::initialize()
{
    MStatus status;

    MFnTypedAttribute tOutputAttr;  // means writable output attribute
    MFnTypedAttribute tInputAttr;  // meanst read-only input attribute
    MFnMatrixAttribute mAttr;
    MFnNumericAttribute nAttr;
    MFnEnumAttribute eAttr;

    // Initialize Mesh A
    meshA = tInputAttr.create(MESH_A, MESH_A, MFnData::kMesh, MObject::kNullObj, &status);
    status = addAttribute(meshA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Mesh B
    meshB = tInputAttr.create(MESH_B, MESH_B, MFnData::kMesh, MObject::kNullObj, &status);
    status = addAttribute(meshB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Mesh A
    smoothMeshA = tInputAttr.create("inSmoothMeshA", "inSmoothMeshA", MFnData::kMesh, MObject::kNullObj, &status);
    status = addAttribute(smoothMeshA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Mesh B
    smoothMeshB = tInputAttr.create("inSmoothMeshB", "inSmoothMeshB", MFnData::kMesh, MObject::kNullObj, &status);
    status = addAttribute(smoothMeshB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Offset Matrix
    offsetMatrixA = mAttr.create(OFFSET_MATRIX_A, OFFSET_MATRIX_A);
    status = addAttribute(offsetMatrixA);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    offsetMatrixB = mAttr.create(OFFSET_MATRIX_B, OFFSET_MATRIX_B);
    status = addAttribute(offsetMatrixB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Showing Result of Intersection
    showMeshA = nAttr.create(SHOW_MESH_A, SHOW_MESH_A, MFnNumericData::kBoolean, 1);
    status = addAttribute(showMeshA);
    nAttr.setStorable(true);
    nAttr.setWritable(true);
    nAttr.setReadable(false);
    nAttr.setKeyable(true);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    showMeshB = nAttr.create(SHOW_MESH_B, SHOW_MESH_B, MFnNumericData::kBoolean, 1);
    status = addAttribute(showMeshB);
    nAttr.setStorable(true);
    nAttr.setWritable(true);
    nAttr.setReadable(false);
    nAttr.setKeyable(true);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Rest Intersected
    restIntersected = nAttr.create(REST_INTERSECTED, REST_INTERSECTED, MFnNumericData::kInt, -1);
    nAttr.setStorable(true);
    nAttr.setKeyable(false);
    nAttr.setWritable(false);
    nAttr.setReadable(true);
    status = addAttribute(restIntersected);

    // Initialize Vertex Checksum of Meshes
    vertexChecksumA = nAttr.create(VERTEX_CHECKSUM_A, VERTEX_CHECKSUM_A, MFnNumericData::kInt, -1);
    nAttr.setStorable(true);
    nAttr.setKeyable(false);
    nAttr.setWritable(false);
    nAttr.setReadable(false);
    status = addAttribute(vertexChecksumA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    vertexChecksumB = nAttr.create(VERTEX_CHECKSUM_B, VERTEX_CHECKSUM_B, MFnNumericData::kInt, -1);
    nAttr.setStorable(true);
    nAttr.setKeyable(false);
    nAttr.setWritable(false);
    nAttr.setReadable(false);
    status = addAttribute(vertexChecksumB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    smoothModeA = nAttr.create("smoothModeA", "smoothModeA", MFnNumericData::kInt, 0);
    nAttr.setStorable(false);
    nAttr.setKeyable(true);
    nAttr.setWritable(true);
    nAttr.setReadable(false);
    status = addAttribute(smoothModeA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    smoothModeB = nAttr.create("smoothModeB", "smoothModeB", MFnNumericData::kInt, 0);
    nAttr.setStorable(false);
    nAttr.setKeyable(true);
    nAttr.setWritable(true);
    nAttr.setReadable(false);
    status = addAttribute(smoothModeB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    smoothLevelA = nAttr.create("smoothLevelA", "smoothLevelA", MFnNumericData::kInt, 0);
    nAttr.setStorable(true);
    nAttr.setKeyable(true);
    nAttr.setWritable(true);
    nAttr.setReadable(true);
    status = addAttribute(smoothLevelA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    smoothLevelB = nAttr.create("smoothLevelB", "smoothLevelB", MFnNumericData::kInt, 0);
    nAttr.setStorable(true);
    nAttr.setKeyable(true);
    nAttr.setWritable(true);
    nAttr.setReadable(true);
    status = addAttribute(smoothLevelB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Kernel
    kernelType = eAttr.create(KERNEL, KERNEL, 0, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    eAttr.addField("BVH", 0);
    eAttr.addField("Octree", 1);
    eAttr.addField("KDTree", 2);
    status = addAttribute(kernelType);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Collision mode
    collisionMode = eAttr.create(COLLISION_MODE, COLLISION_MODE, 0, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    eAttr.addField("Kernel to Triangle", 0);
    eAttr.addField("Kernel to Kernel", 1);
    status = addAttribute(collisionMode);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Output Intersected
    outputIntersected = nAttr.create(OUTPUT_INTERSECTED, OUTPUT_INTERSECTED, MFnNumericData::kBoolean, 0);
    nAttr.setStorable(true);
    nAttr.setKeyable(false);
    nAttr.setWritable(false);
    nAttr.setReadable(true);
    status = addAttribute(outputIntersected);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Add dependencies
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothModeA, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothModeB, vertexChecksumB));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothMeshA, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothMeshB, vertexChecksumB));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothLevelA, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothLevelB, vertexChecksumB));

    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(meshA, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(meshB, vertexChecksumB));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(offsetMatrixA, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(offsetMatrixB, vertexChecksumB));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(showMeshA, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(showMeshB, vertexChecksumB));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(kernelType, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(collisionMode, vertexChecksumA));

    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(offsetMatrixA, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(offsetMatrixB, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(meshA, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(meshB, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothMeshA, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothMeshB, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothModeA, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothModeB, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothLevelA, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(smoothLevelB, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(showMeshA, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(showMeshB, outputIntersected));

    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(kernelType, outputIntersected));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(collisionMode, outputIntersected));

    return MS::kSuccess;
}


MStatus IntersectionMarkerNode::preEvaluation(
    const MDGContext& context,
    const MEvaluationNode& evaluationNode
) {
    if (context.isNormal()) {
        MStatus status;
        bool dirty = false;
        dirty = dirty || evaluationNode.dirtyPlugExists(meshA, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(meshB, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(smoothMeshA, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(smoothMeshB, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(offsetMatrixA, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(offsetMatrixB, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(kernelType, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(collisionMode, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(showMeshA, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(showMeshB, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(smoothModeA, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(smoothModeB, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(smoothLevelA, &status);
        dirty = dirty || evaluationNode.dirtyPlugExists(smoothLevelB, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);

        if (dirty) {
            MHWRender::MRenderer::setGeometryDrawDirty(thisMObject());
        }
    }
    return MStatus::kSuccess;
}


MStatus IntersectionMarkerNode::postEvaluation(
    const  MDGContext& context,
    const MEvaluationNode& evaluationNode,
    PostEvaluationType evalType
) {
    // TODO: Implement this function
    MStatus status;

    // MGlobal::displayInfo("node Post Evaluation");
    if(!context.isNormal()) {
        return MStatus::kFailure;
    }

    if(evalType == kLeaveDirty)
    {
    }
    else if (
        (evaluationNode.dirtyPlugExists(meshA, &status) && status ) || 
        (evaluationNode.dirtyPlugExists(meshB, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(smoothMeshA, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(smoothMeshB, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(offsetMatrixA, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(offsetMatrixB, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(kernelType, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(collisionMode, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(showMeshA, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(showMeshB, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(smoothModeA, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(smoothModeB, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(smoothLevelA, &status) && status ) ||
        (evaluationNode.dirtyPlugExists(smoothLevelB, &status) && status )
    ) {
        MDataBlock block = forceCache();
        MDataHandle meshAHandle = block.inputValue(meshA, &status);
        MDataHandle meshBHandle = block.inputValue(meshB, &status);
        MHWRender::MRenderer::setGeometryDrawDirty(thisMObject());
    }
   return MStatus::kSuccess;
}


// The compute function is called when the node is marked dirty in Maya, 
// meaning it has been modified in some way. In this function, we need to
// perform intersection tests and determine where to draw markers based on the results.
MStatus IntersectionMarkerNode::compute(const MPlug &plug, MDataBlock &dataBlock)
{
    MStatus status;
    // MGlobal::displayInfo(MString("Computing...: ") + plug.name());

    // Check if the plug parameter corresponds to the attribute that this node
    // is supposed to handle
    if (plug != outputIntersected) {
        // return MStatus::kUnknownParameter;
    }

    // Get necessary input data from the dataBlock. This is usually data from
    // the input attributes of the node.
    MDataHandle meshAHandle = dataBlock.inputValue(meshA, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get meshA data handle");
        return status;
    }
    MDataHandle meshBHandle = dataBlock.inputValue(meshB, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get meshB data handle");
        return status;
    }
    MDataHandle offsetAHandle = dataBlock.inputValue(offsetMatrixA, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get offset A data handle");
        return status;
    }

    MDataHandle offsetBHandle = dataBlock.inputValue(offsetMatrixB, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get offset B data handle");
        return status;
    }

    MDataHandle smoothModeAHandle = dataBlock.inputValue(smoothModeA, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get smoothModeA data handle");
        return status;
    }

    MDataHandle smoothModeBHandle = dataBlock.inputValue(smoothModeB, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get smoothModeB data handle");
        return status;
    }

    MDataHandle smoothLevelAHandle = dataBlock.inputValue(smoothLevelA, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get smoothLevelA data handle");
        return status;
    }

    MDataHandle smoothLevelBHandle = dataBlock.inputValue(smoothLevelB, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get smoothLevelB data handle");
        return status;
    }

    MDataHandle smoothMeshAHandle = dataBlock.inputValue(smoothMeshA, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get smoothMeshA data handle");
        return status;
    }

    MDataHandle smoothMeshBHandle = dataBlock.inputValue(smoothMeshB, &status);
    if(status != MStatus::kSuccess) {
        MGlobal::displayError("Failed to get smoothMeshB data handle");
        return status;
    }

    MDataHandle kernelHandle = dataBlock.inputValue(kernelType, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    short kernelVal = kernelHandle.asShort();
    kernelHandle.setClean();

    MDataHandle modeHandle = dataBlock.inputValue(collisionMode, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    short mode = modeHandle.asShort();
    modeHandle.setClean();

    int smoothModeAObject = smoothModeAHandle.asInt();
    int smoothModeBObject = smoothModeBHandle.asInt();

    smoothModeAHandle.setClean();
    smoothModeBHandle.setClean();
    smoothLevelAHandle.setClean();
    smoothLevelBHandle.setClean();

    // Get the MObject of the meshes
    // MObject meshAObject = meshAHandle.asMesh();
    // MObject meshBObject = meshBHandle.asMesh();
    MObject meshAObject;
    if( smoothModeAObject == 0 ) {
        meshAObject = meshAHandle.asMesh();
    } else {
        meshAObject = smoothMeshAHandle.asMesh();
    }

    MObject meshBObject;
    if( smoothModeBObject == 0 ) {
        meshBObject = meshBHandle.asMesh();
    } else {
        meshBObject = smoothMeshBHandle.asMesh();
    }

    MMatrix offsetA = offsetAHandle.asMatrix();
    MMatrix offsetB = offsetBHandle.asMatrix();

    MDataHandle showMeshAHandle = dataBlock.inputValue(showMeshA);
    MDataHandle showMeshBHandle = dataBlock.inputValue(showMeshB);
    bool showA = showMeshAHandle.asBool();
    bool showB = showMeshBHandle.asBool();
    showMeshAHandle.setClean();
    showMeshBHandle.setClean();

    // -------------------------------------------------------------------------------------------
    // update checksums
    // MGlobal::displayInfo("update checksums...");
    int meshCheckA = getVertexChecksum(meshAObject, offsetA) ^ smoothModeAObject;
    int meshCheckB = getVertexChecksum(meshBObject, offsetB) ^ smoothModeBObject;

    MDataHandle vertexChecksumAHandle = dataBlock.outputValue(vertexChecksumA);
    MDataHandle vertexChecksumBHandle = dataBlock.outputValue(vertexChecksumB);

    int checkA = vertexChecksumAHandle.asInt();
    int checkB = vertexChecksumBHandle.asInt();
    int newCheckA = meshCheckA ^ int(showA) ^ (int(kernelVal) << 8) ^ (int(mode) << 12);
    int newCheckB = meshCheckB ^ int(showB);

    // If the checksums and kernel/mode settings are unchanged, we don't need to recompute.
    if (hasComputed_ &&
        checkA == newCheckA &&
        checkB == newCheckB &&
        lastKernelType_ == kernelVal &&
        lastCollisionMode_ == mode) {
        vertexChecksumAHandle.setClean();
        vertexChecksumBHandle.setClean();
        MDataHandle outputIntersectedHandle = dataBlock.outputValue(outputIntersected, &status);
        outputIntersectedHandle.set((intersectedFaceIdsA.size() > 0) || (intersectedFaceIdsB.size() > 0));
        outputIntersectedHandle.setClean();
        dataBlock.setClean(plug);

        return MS::kSuccess;
    }

    // -------------------------------------------------------------------------------------------
    // Calculate intersections
    // -------------------------------------------------------------------------------------------

    // Check if the result is cached
    CacheKeyType key{ meshCheckA, meshCheckB, kernelVal, mode };
    CacheResultType res;
    if (this->cache.tryGet(key, res)) {

        this->intersectedFaceIdsA = res.first;
        this->intersectedFaceIdsB = res.second;

    } else {

        // The result is not in the cache
        this->intersectedFaceIdsA.clear();
        this->intersectedFaceIdsB.clear();

        if (kernelVal == 0) {
            // Persistent Embree dynamic BVH refit + rtcCollide fast path
            if (!embreeA_) {
                embreeA_ = std::make_unique<EmbreeKernel>();
            }
            if (!embreeB_) {
                embreeB_ = std::make_unique<EmbreeKernel>();
            }

            status = embreeA_->update(meshAObject, offsetA);
            CHECK_MSTATUS_AND_RETURN_IT(status);
            status = embreeB_->update(meshBObject, offsetB);
            CHECK_MSTATUS_AND_RETURN_IT(status);

            embreeA_->collide(*embreeB_, this->intersectedFaceIdsA, this->intersectedFaceIdsB);
        } else {
            // Build kernel A (Octree / KDTree)
            std::shared_ptr<SpatialDivisionKernel> kernelA = createKernel(kernelVal);
            if (!kernelA) {
                MGlobal::displayError("Invalid kernel type");
                return MStatus::kFailure;
            }
            MBoundingBox bboxA = getBoundingBox(smoothModeAObject == 0 ? meshA : smoothMeshA);
            bboxA.transformUsing(offsetA);
            status = kernelA->build(meshAObject, bboxA, offsetA);
            CHECK_MSTATUS_AND_RETURN_IT(status);

            if (mode == 0) {
                // Kernel A vs Mesh B Triangles
                status = checkIntersections(meshAObject, meshBObject, kernelA, offsetB);
                if(status != MStatus::kSuccess) {
                    MGlobal::displayError("Failed to check intersections");
                    return status;
                }

            } else if (mode == 1) {
                // Kernel A vs Kernel B
                std::shared_ptr<SpatialDivisionKernel> kernelB = createKernel(kernelVal);
                if (!kernelB) {
                    MGlobal::displayError("Invalid kernel type");
                    return MStatus::kFailure;
                }
                MBoundingBox bboxB = getBoundingBox(smoothModeBObject == 0 ? meshB : smoothMeshB);
                bboxB.transformUsing(offsetB);
                status = kernelB->build(meshBObject, bboxB, offsetB);
                CHECK_MSTATUS_AND_RETURN_IT(status);

                K2KIntersection pairs = kernelA->intersectKernelKernel(*kernelB);
                for (const auto& pair : pairs.first) {
                    this->intersectedFaceIdsA.insert(pair.faceIndex);
                }
                for (const auto& pair : pairs.second) {
                    this->intersectedFaceIdsB.insert(pair.faceIndex);
                }

            } else {
                MGlobal::displayError("Invalid collision mode");
                return MStatus::kFailure;
            }
        }

        // -------------------------------------------------------------------------------------------
        // Store the result in the cache
        CacheResultType newRes{this->intersectedFaceIdsA, this->intersectedFaceIdsB};
        this->cache.put(key, newRes);
    }

    // Commit checksums and cached state only after intersection computation succeeds
    vertexChecksumAHandle.set(newCheckA);
    vertexChecksumAHandle.setClean();
    vertexChecksumBHandle.set(newCheckB);
    vertexChecksumBHandle.setClean();
    lastKernelType_ = kernelVal;
    lastCollisionMode_ = mode;
    hasComputed_ = true;

    // Get output data handle
    MDataHandle outputIntersectedHandle = dataBlock.outputValue(outputIntersected, &status);
    outputIntersectedHandle.set((intersectedFaceIdsA.size() > 0) || (intersectedFaceIdsB.size() > 0));
    outputIntersectedHandle.setClean();

    // clean up
    meshAHandle.setClean();
    meshBHandle.setClean();
    outputIntersectedHandle.setClean();
    dataBlock.setClean(plug);

    smoothMeshAHandle.setClean();
    smoothMeshBHandle.setClean();

    return MStatus::kSuccess;
}


MStatus IntersectionMarkerNode::checkIntersections(
    MObject &meshAObject,
    MObject &meshBObject,
    std::shared_ptr<SpatialDivisionKernel> kernel,
    MMatrix offset
){
    MStatus status;
    // MGlobal::displayInfo("checkIntersections...");
    intersectedFaceIdsA.clear();
    intersectedFaceIdsB.clear();

    // Iterate through the polygons in meshB
    MFnMesh meshBFn(meshBObject);
    int numPolygons = meshBFn.numPolygons();

    MIntArray triangleCounts;   // number of triangles in each face
    MIntArray triangleVertices; // The triangle vertex Ids for each triangle
    MIntArray triangleIndices;  // The index array for each triangle in face vertex space
    MPointArray vertexPositions;

    meshBFn.getTriangles(triangleCounts, triangleVertices);
    meshBFn.getTriangleOffsets(triangleCounts, triangleIndices);
    meshBFn.getPoints(vertexPositions, MSpace::kObject);

    // Calculate the offset into the triangleVertices array for each polygon
    // And similarly, calculate the offset into the triangleIndices array for each polygon
    MIntArray polygonTriangleOffsets(numPolygons, 0);
    // MIntArray polygonIndexOffsets(numPolygons, 0);

    for (int polygonIndex = 1; polygonIndex < numPolygons; polygonIndex++) {
        int previousTriangles = triangleCounts[polygonIndex - 1];
        polygonTriangleOffsets[polygonIndex] = polygonTriangleOffsets[polygonIndex - 1] + previousTriangles * 3;
        // polygonIndexOffsets[polygonIndex] = polygonIndexOffsets[polygonIndex - 1] + previousTriangles;
    }

    // #pragma omp parallel
    {
        std::unordered_set<int> intersectedFaceIdsLocalA;
        std::unordered_set<int> intersectedFaceIdsLocalB;

        // #pragma omp for
        for (int polygonIndex = 0; polygonIndex < numPolygons; polygonIndex++) {

            TriangleData triangle;
            int numTrianglesInPolygon = triangleCounts[polygonIndex];
            int triangleVerticesOffset = polygonTriangleOffsets[polygonIndex];
            // int triangleIndicesOffset = polygonIndexOffsets[polygonIndex];

            for (int triangleIndex = 0; triangleIndex < numTrianglesInPolygon; triangleIndex++) {
                // Get the vertex positions of each triangle

                int vertexId0 = triangleVertices[triangleVerticesOffset + triangleIndex * 3 + 0];
                int vertexId1 = triangleVertices[triangleVerticesOffset + triangleIndex * 3 + 1];
                int vertexId2 = triangleVertices[triangleVerticesOffset + triangleIndex * 3 + 2];
                MPoint p0 = vertexPositions[vertexId0] * offset;
                MPoint p1 = vertexPositions[vertexId1] * offset;
                MPoint p2 = vertexPositions[vertexId2] * offset;
                TriangleData triangle(polygonIndex, triangleIndex, p0, p1, p2);

                // Check intersection between triangle and the octree (kernel)
                std::vector<TriangleData> intersectedTriangles = kernel->intersectKernelTriangle(triangle);

                // If there is any intersection, store the intersection data into intersectedVertexIdsLocal
                if (!intersectedTriangles.empty()) {
                    for(int k = 0; k < intersectedTriangles.size(); ++k) {
                        int a = intersectedTriangles[k].faceIndex;
                        int b = polygonIndex;
                        intersectedFaceIdsLocalA.insert(a);
                        intersectedFaceIdsLocalB.insert(b);
                    }
                }
            }
        }

        // #pragma omp critical
        {
            intersectedFaceIdsA.insert(intersectedFaceIdsLocalA.begin(), intersectedFaceIdsLocalA.end());
            intersectedFaceIdsB.insert(intersectedFaceIdsLocalB.begin(), intersectedFaceIdsLocalB.end());
        }
    }

    return MStatus::kSuccess;
}


std::shared_ptr<SpatialDivisionKernel> IntersectionMarkerNode::createKernel(short kernelValue) const
{
    switch (kernelValue) {
    case 0: // Embree
        return std::make_unique<EmbreeKernel>();
    case 1: // Octree
        return std::make_unique<OctreeKernel>();
    case 2: // KDTree
        return std::make_unique<KDTreeKernel>();
    default:
        return nullptr;
    }
}

std::shared_ptr<SpatialDivisionKernel> IntersectionMarkerNode::getActiveKernel() const
{
    // Get the value of the 'kernel' attribute
    MPlug kernelPlug(thisMObject(), kernelType);
    short kernelValue;
    kernelPlug.getValue(kernelValue);

    return createKernel(kernelValue);
}


MStatus IntersectionMarkerNode::getInputDagMesh(const MObject inputAttr, MFnMesh &outMesh) const
{
    MPlug inputMeshPlug(thisMObject(), inputAttr);
    MObject value = inputMeshPlug.asMObject();
    outMesh.setObject(value);
    
    return MStatus::kSuccess; 
}


MStatus IntersectionMarkerNode::getSmoothMode( const MObject inputAttr, int &outSmoothMode ) const
{
    MPlug inputMeshPlug(thisMObject(), inputAttr);

    outSmoothMode = inputMeshPlug.asInt();
    return MStatus::kSuccess;

}


MStatus IntersectionMarkerNode::getOffsetMatrix(const MObject inputAttr, MMatrix &outMatrix) const
{
    MPlug inputMeshPlug(thisMObject(), inputAttr);

    MObject value = inputMeshPlug.asMObject();
    MFnMatrixData data(value);
    outMatrix = data.matrix();
    
    return MStatus::kSuccess; 
}


// Returns the bounding box of the mesh,
// due to the fact that the MObject have no DAG information,
// no dag path can returns no bounding box.
// we need to get the DAG path of the mesh node first by traversing the input plug.
MBoundingBox IntersectionMarkerNode::getBoundingBox(const MObject &meshObject) const
{
    MFnMesh fnMesh;

    // TODO: check the MSatus
    getInputDagMesh(meshObject, fnMesh);
    MBoundingBox bbox = fnMesh.boundingBox();

    return bbox;
}


MStatus IntersectionMarkerNode::getChecksumA(int &outChecksum) const
{
    MPlug checksumPlug(thisMObject(), vertexChecksumA);
    outChecksum = checksumPlug.asInt();
    return MStatus::kSuccess;
}


MStatus IntersectionMarkerNode::getChecksumB(int &outChecksum) const
{
    MPlug checksumPlug(thisMObject(), vertexChecksumB);
    outChecksum = checksumPlug.asInt();
    return MStatus::kSuccess;
}
