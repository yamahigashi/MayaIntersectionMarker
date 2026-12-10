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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_set>
#include <vector>

#include <maya/MArrayDataHandle.h>
#include <maya/MDagPath.h>
#include <maya/MDataBlock.h>
#include <maya/MDGContext.h>
#include <maya/MFnCompoundAttribute.h>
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
#include <maya/MViewport2Renderer.h>


MObject IntersectionMarkerNode::meshA;
MObject IntersectionMarkerNode::meshB;
MObject IntersectionMarkerNode::smoothMeshA;
MObject IntersectionMarkerNode::smoothMeshB;
MObject IntersectionMarkerNode::offsetMatrixA;
MObject IntersectionMarkerNode::offsetMatrixB;
MObject IntersectionMarkerNode::extraMeshesB;
MObject IntersectionMarkerNode::extraMeshB;
MObject IntersectionMarkerNode::extraSmoothMeshB;
MObject IntersectionMarkerNode::extraSmoothModeB;
MObject IntersectionMarkerNode::extraSmoothLevelB;
MObject IntersectionMarkerNode::extraOffsetMatrixB;
MObject IntersectionMarkerNode::restIntersected;

MObject IntersectionMarkerNode::vertexChecksumA;
MObject IntersectionMarkerNode::vertexChecksumB;
MObject IntersectionMarkerNode::showMeshA;
MObject IntersectionMarkerNode::showMeshB;
MObject IntersectionMarkerNode::xrayMode;
MObject IntersectionMarkerNode::colorA;
MObject IntersectionMarkerNode::colorB;
MObject IntersectionMarkerNode::opacity;
MObject IntersectionMarkerNode::selfIntersection;
MObject IntersectionMarkerNode::showContourLines;
MObject IntersectionMarkerNode::contourColor;
MObject IntersectionMarkerNode::contourLineWidth;
MObject IntersectionMarkerNode::kernelType;
MObject IntersectionMarkerNode::collisionMode;

MObject IntersectionMarkerNode::smoothModeA;
MObject IntersectionMarkerNode::smoothModeB;
MObject IntersectionMarkerNode::smoothLevelA;
MObject IntersectionMarkerNode::smoothLevelB;

MObject IntersectionMarkerNode::outputIntersected;
MObject IntersectionMarkerNode::outIntersectedFacesA;
MObject IntersectionMarkerNode::outIntersectedFacesB;

namespace {

inline int foldChecksum64(uint64_t h)
{
    return static_cast<int>(h ^ (h >> 32));
}

void appendEmbreeCachedTriangles(
    const EmbreeKernel& kernel,
    const std::vector<int>& hitFaces,
    MPointArray& outTriangles
) {
    if (hitFaces.empty() || !kernel.hasGeometry()) {
        return;
    }

    const int numPolys = kernel.numPolygons();
    if (numPolys <= 0) {
        return;
    }

    std::vector<uint8_t> hitMask(static_cast<size_t>(numPolys), 0);
    for (int f : hitFaces) {
        if (f >= 0 && f < numPolys) {
            hitMask[static_cast<size_t>(f)] = 1;
        }
    }

    const auto& verts = kernel.worldVertices();
    const auto& indices = kernel.triIndices();
    const auto& triToFace = kernel.triToFaceId();
    const size_t numTris = triToFace.size();
    const size_t numVerts = verts.size();

    for (size_t t = 0; t < numTris; ++t) {
        const int faceId = triToFace[t];
        if (faceId < 0 || faceId >= numPolys || !hitMask[static_cast<size_t>(faceId)]) {
            continue;
        }

        const size_t base = t * 3;
        if (base + 2 >= indices.size()) {
            continue;
        }
        const uint32_t i0 = indices[base + 0];
        const uint32_t i1 = indices[base + 1];
        const uint32_t i2 = indices[base + 2];
        if (i0 >= numVerts || i1 >= numVerts || i2 >= numVerts) {
            continue;
        }

        const glm::dvec3& v0 = verts[i0];
        const glm::dvec3& v1 = verts[i1];
        const glm::dvec3& v2 = verts[i2];

        glm::dvec3 n = glm::cross(v1 - v0, v2 - v0);
        const double len2 = glm::dot(n, n);
        if (len2 > 1e-24) {
            n *= (0.001 / std::sqrt(len2));
        } else {
            n = glm::dvec3(0.0, 0.0, 0.0);
        }

        outTriangles.append(MPoint(v0.x + n.x, v0.y + n.y, v0.z + n.z));
        outTriangles.append(MPoint(v1.x + n.x, v1.y + n.y, v1.z + n.z));
        outTriangles.append(MPoint(v2.x + n.x, v2.y + n.y, v2.z + n.z));
    }
}

} // namespace

IntersectionMarkerNode::IntersectionMarkerNode() {}
IntersectionMarkerNode::~IntersectionMarkerNode() {}

void* IntersectionMarkerNode::creator()
{
    return new IntersectionMarkerNode();
}

void IntersectionMarkerNode::postConstructor()
{
    setExistWithoutInConnections(false);
}


MStatus IntersectionMarkerNode::initialize()
{
    MStatus status;

    MFnTypedAttribute tInputAttr;
    MFnMatrixAttribute mAttr;
    MFnNumericAttribute nAttr;
    MFnEnumAttribute eAttr;

    // Initialize Mesh A
    meshA = tInputAttr.create(MESH_A, MESH_A, MFnData::kMesh, MObject::kNullObj, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    status = addAttribute(meshA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Mesh B
    meshB = tInputAttr.create(MESH_B, MESH_B, MFnData::kMesh, MObject::kNullObj, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    status = addAttribute(meshB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Smooth Mesh A
    smoothMeshA = tInputAttr.create("inSmoothMeshA", "inSmoothMeshA", MFnData::kMesh, MObject::kNullObj, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    status = addAttribute(smoothMeshA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Smooth Mesh B
    smoothMeshB = tInputAttr.create("inSmoothMeshB", "inSmoothMeshB", MFnData::kMesh, MObject::kNullObj, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    status = addAttribute(smoothMeshB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Initialize Offset Matrix
    offsetMatrixA = mAttr.create(OFFSET_MATRIX_A, OFFSET_MATRIX_A);
    status = addAttribute(offsetMatrixA);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    offsetMatrixB = mAttr.create(OFFSET_MATRIX_B, OFFSET_MATRIX_B);
    status = addAttribute(offsetMatrixB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    MFnCompoundAttribute compound;
    extraMeshesB = compound.create("extraMeshesB", "emb", &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(compound.setArray(true));
    CHECK_MSTATUS_AND_RETURN_IT(compound.setUsesArrayDataBuilder(true));
    extraMeshB = tInputAttr.create("extraMeshB", "embi", MFnData::kMesh, MObject::kNullObj, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    extraSmoothMeshB = tInputAttr.create("extraSmoothMeshB", "emsb", MFnData::kMesh, MObject::kNullObj, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    extraSmoothModeB = nAttr.create("extraSmoothModeB", "esmb", MFnNumericData::kInt, 0, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    extraSmoothLevelB = nAttr.create("extraSmoothLevelB", "eslb", MFnNumericData::kInt, 2, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    extraOffsetMatrixB = mAttr.create("extraOffsetMatrixB", "eomb", MFnMatrixAttribute::kDouble, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(mAttr.setDefault(MMatrix::identity));
    for (const auto& child : {extraMeshB, extraSmoothMeshB, extraSmoothModeB, extraSmoothLevelB, extraOffsetMatrixB}) {
        CHECK_MSTATUS_AND_RETURN_IT(compound.addChild(child));
    }
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(extraMeshesB));

    // Showing Result of Intersection
    showMeshA = nAttr.create(SHOW_MESH_A, SHOW_MESH_A, MFnNumericData::kBoolean, 1);
    nAttr.setStorable(true);
    nAttr.setWritable(true);
    nAttr.setReadable(false);
    nAttr.setKeyable(true);
    status = addAttribute(showMeshA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    showMeshB = nAttr.create(SHOW_MESH_B, SHOW_MESH_B, MFnNumericData::kBoolean, 1);
    nAttr.setStorable(true);
    nAttr.setWritable(true);
    nAttr.setReadable(false);
    nAttr.setKeyable(true);
    status = addAttribute(showMeshB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    xrayMode = nAttr.create("xrayMode", "xr", MFnNumericData::kBoolean, false, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(xrayMode));

    colorA = nAttr.createColor("colorA", "ca", &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setDefault(1.0f, 0.0f, 0.0f));
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(colorA));

    colorB = nAttr.createColor("colorB", "cb", &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setDefault(1.0f, 0.0f, 0.0f));
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(colorB));

    opacity = nAttr.create("opacity", "op", MFnNumericData::kFloat, 1.0f, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setMin(0));
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setMax(1));
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(opacity));

    selfIntersection = nAttr.create("selfIntersection", "si", MFnNumericData::kBoolean, false, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setKeyable(true));
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setStorable(true));
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(selfIntersection));

    showContourLines = nAttr.create("showContourLines", "scl", MFnNumericData::kBoolean, true, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(showContourLines));

    contourColor = nAttr.createColor("contourColor", "cc", &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setDefault(1.0f, 0.95f, 0.1f));
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(contourColor));

    contourLineWidth = nAttr.create("contourLineWidth", "clw", MFnNumericData::kFloat, 2.0f, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setMin(0.5));
    CHECK_MSTATUS_AND_RETURN_IT(nAttr.setMax(10));
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(contourLineWidth));

    // Initialize Rest Intersected
    restIntersected = nAttr.create(REST_INTERSECTED, REST_INTERSECTED, MFnNumericData::kInt, -1);
    nAttr.setStorable(true);
    nAttr.setKeyable(false);
    nAttr.setWritable(false);
    nAttr.setReadable(true);
    status = addAttribute(restIntersected);
    CHECK_MSTATUS_AND_RETURN_IT(status);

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

    auto addFaceOutput = [&](MObject& attr, const char* name, const char* shortName) -> MStatus {
        MFnIntArrayData arrayData;
        MObject empty = arrayData.create(MIntArray(), &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        attr = tInputAttr.create(name, shortName, MFnData::kIntArray, empty, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        CHECK_MSTATUS_AND_RETURN_IT(tInputAttr.setReadable(true));
        CHECK_MSTATUS_AND_RETURN_IT(tInputAttr.setWritable(false));
        CHECK_MSTATUS_AND_RETURN_IT(tInputAttr.setStorable(false));
        return addAttribute(attr);
    };
    CHECK_MSTATUS_AND_RETURN_IT(addFaceOutput(outIntersectedFacesA, "outIntersectedFacesA", "ofa"));
    CHECK_MSTATUS_AND_RETURN_IT(addFaceOutput(outIntersectedFacesB, "outIntersectedFacesB", "ofb"));

    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(selfIntersection, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(selfIntersection, vertexChecksumB));

    for (const auto& input : {extraMeshesB, extraMeshB, extraSmoothMeshB, extraSmoothModeB, extraSmoothLevelB, extraOffsetMatrixB}) {
        for (const auto& output : {vertexChecksumB, outputIntersected, outIntersectedFacesA, outIntersectedFacesB}) {
            CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(input, output));
        }
    }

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
    for (const MObject& attr : {xrayMode, colorA, colorB, opacity, showContourLines, contourColor, contourLineWidth}) {
        CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(attr, vertexChecksumA));
    }
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(showMeshA, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(showMeshB, vertexChecksumB));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(kernelType, vertexChecksumA));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(collisionMode, vertexChecksumA));

    for (const auto& input : {meshA, meshB, offsetMatrixA, offsetMatrixB, smoothMeshA, smoothMeshB,
                              smoothModeA, smoothModeB, smoothLevelA, smoothLevelB, showMeshA, showMeshB,
                              kernelType, collisionMode, selfIntersection, showContourLines}) {
        for (const auto& output : {outputIntersected, outIntersectedFacesA, outIntersectedFacesB}) {
            CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(input, output));
        }
    }

    return MS::kSuccess;
}


namespace {

bool isDirtyEvaluationInput(const MEvaluationNode& evaluationNode)
{
    MStatus status;
    const MObject attrs[] = {
        IntersectionMarkerNode::vertexChecksumA,
        IntersectionMarkerNode::vertexChecksumB,
        IntersectionMarkerNode::meshA,
        IntersectionMarkerNode::meshB,
        IntersectionMarkerNode::smoothMeshA,
        IntersectionMarkerNode::smoothMeshB,
        IntersectionMarkerNode::offsetMatrixA,
        IntersectionMarkerNode::offsetMatrixB,
        IntersectionMarkerNode::extraMeshesB,
        IntersectionMarkerNode::extraMeshB,
        IntersectionMarkerNode::extraSmoothMeshB,
        IntersectionMarkerNode::extraSmoothModeB,
        IntersectionMarkerNode::extraSmoothLevelB,
        IntersectionMarkerNode::extraOffsetMatrixB,
        IntersectionMarkerNode::selfIntersection,
        IntersectionMarkerNode::kernelType,
        IntersectionMarkerNode::collisionMode,
        IntersectionMarkerNode::showMeshA,
        IntersectionMarkerNode::showMeshB,
        IntersectionMarkerNode::smoothModeA,
        IntersectionMarkerNode::smoothModeB,
        IntersectionMarkerNode::smoothLevelA,
        IntersectionMarkerNode::smoothLevelB,
        IntersectionMarkerNode::xrayMode,
        IntersectionMarkerNode::colorA,
        IntersectionMarkerNode::colorB,
        IntersectionMarkerNode::opacity,
        IntersectionMarkerNode::showContourLines,
        IntersectionMarkerNode::contourColor,
        IntersectionMarkerNode::contourLineWidth,
    };
    for (const MObject& attr : attrs) {
        if (evaluationNode.dirtyPlugExists(attr, &status) && status) {
            return true;
        }
    }
    return false;
}

bool isVisualOrInputAttr(const MObject& attr)
{
    return attr == IntersectionMarkerNode::meshA ||
           attr == IntersectionMarkerNode::meshB ||
           attr == IntersectionMarkerNode::smoothMeshA ||
           attr == IntersectionMarkerNode::smoothMeshB ||
           attr == IntersectionMarkerNode::offsetMatrixA ||
           attr == IntersectionMarkerNode::offsetMatrixB ||
           attr == IntersectionMarkerNode::extraMeshesB ||
           attr == IntersectionMarkerNode::extraMeshB ||
           attr == IntersectionMarkerNode::extraSmoothMeshB ||
           attr == IntersectionMarkerNode::extraSmoothModeB ||
           attr == IntersectionMarkerNode::extraSmoothLevelB ||
           attr == IntersectionMarkerNode::extraOffsetMatrixB ||
           attr == IntersectionMarkerNode::selfIntersection ||
           attr == IntersectionMarkerNode::kernelType ||
           attr == IntersectionMarkerNode::collisionMode ||
           attr == IntersectionMarkerNode::showMeshA ||
           attr == IntersectionMarkerNode::showMeshB ||
           attr == IntersectionMarkerNode::smoothModeA ||
           attr == IntersectionMarkerNode::smoothModeB ||
           attr == IntersectionMarkerNode::smoothLevelA ||
           attr == IntersectionMarkerNode::smoothLevelB ||
           attr == IntersectionMarkerNode::xrayMode ||
           attr == IntersectionMarkerNode::colorA ||
           attr == IntersectionMarkerNode::colorB ||
           attr == IntersectionMarkerNode::opacity ||
           attr == IntersectionMarkerNode::showContourLines ||
           attr == IntersectionMarkerNode::contourColor ||
           attr == IntersectionMarkerNode::contourLineWidth;
}

} // namespace


MStatus IntersectionMarkerNode::setDependentsDirty(const MPlug& plug, MPlugArray& plugArray)
{
    const MObject attr = plug.attribute();
    bool triggerDraw = isVisualOrInputAttr(attr);
    if (!triggerDraw && plug.isChild()) {
        triggerDraw = isVisualOrInputAttr(plug.parent().attribute());
    }
    if (triggerDraw) {
        MHWRender::MRenderer::setGeometryDrawDirty(thisMObject());
    }
    return MPxLocatorNode::setDependentsDirty(plug, plugArray);
}


MStatus IntersectionMarkerNode::preEvaluation(
    const MDGContext& context,
    const MEvaluationNode& evaluationNode
) {
    if (context.isNormal() && isDirtyEvaluationInput(evaluationNode)) {
        MHWRender::MRenderer::setGeometryDrawDirty(thisMObject());
    }
    return MStatus::kSuccess;
}


MStatus IntersectionMarkerNode::postEvaluation(
    const MDGContext& context,
    const MEvaluationNode& evaluationNode,
    PostEvaluationType evalType
) {
    // Non-normal contexts (Cached Playback / getAttr -time) must succeed without mutating VP2 state.
    if (!context.isNormal()) {
        return MStatus::kSuccess;
    }

    if (evalType != kLeaveDirty && isDirtyEvaluationInput(evaluationNode)) {
        MHWRender::MRenderer::setGeometryDrawDirty(thisMObject());
    }
    return MStatus::kSuccess;
}


MStatus IntersectionMarkerNode::compute(const MPlug &plug, MDataBlock &dataBlock)
{
    if (plug != outputIntersected && plug != vertexChecksumA && plug != vertexChecksumB &&
        plug != outIntersectedFacesA && plug != outIntersectedFacesB) {
        return MS::kUnknownParameter;
    }

    MStatus status;
    const bool isNormalContext = dataBlock.context().isNormal();

    MDataHandle selfHandle = dataBlock.inputValue(selfIntersection, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const bool self = selfHandle.asBool();

    // Read lightweight control plugs first so smoothMeshA/B are only pulled when smoothMode != 0.
    MDataHandle smoothModeAHandle = dataBlock.inputValue(smoothModeA, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const int smoothModeAVal = smoothModeAHandle.asInt();
    smoothModeAHandle.setClean();

    MDataHandle kernelHandle = dataBlock.inputValue(kernelType, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const short kernelVal = kernelHandle.asShort();
    kernelHandle.setClean();

    MDataHandle modeHandle = dataBlock.inputValue(collisionMode, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const short modeVal = modeHandle.asShort();
    modeHandle.setClean();

    MDataHandle offsetAHandle = dataBlock.inputValue(offsetMatrixA, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const MMatrix offsetA = offsetAHandle.asMatrix();
    offsetAHandle.setClean();

    MDataHandle contourHandle = dataBlock.inputValue(showContourLines, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const bool collectLines = contourHandle.asBool();

    MDataHandle showMeshAHandle = dataBlock.inputValue(showMeshA, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const bool showA = showMeshAHandle.asBool();
    showMeshAHandle.setClean();

    // Conditionally pull ONLY the active mesh plug for A and B (avoiding smoothMesh eval when smoothMode == 0).
    MObject meshAObject = MObject::kNullObj;
    if (smoothModeAVal == 0) {
        MDataHandle meshAHandle = dataBlock.inputValue(meshA, &status);
        if (status) {
            meshAObject = meshAHandle.asMesh();
            meshAHandle.setClean();
        }
    } else {
        MDataHandle smoothLevelAHandle = dataBlock.inputValue(smoothLevelA, &status);
        if (status) smoothLevelAHandle.setClean();
        MDataHandle smoothMeshAHandle = dataBlock.inputValue(smoothMeshA, &status);
        if (status) {
            meshAObject = smoothMeshAHandle.asMesh();
            smoothMeshAHandle.setClean();
        }
    }

    MObject meshBObject = MObject::kNullObj;
    MDataHandle smoothModeBHandle = dataBlock.inputValue(smoothModeB, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const int smoothModeBVal = smoothModeBHandle.asInt();
    smoothModeBHandle.setClean();

    MDataHandle offsetBHandle = dataBlock.inputValue(offsetMatrixB, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const MMatrix offsetB = offsetBHandle.asMatrix();
    offsetBHandle.setClean();

    MDataHandle showMeshBHandle = dataBlock.inputValue(showMeshB, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const bool showB = showMeshBHandle.asBool();
    showMeshBHandle.setClean();

    if (smoothModeBVal == 0) {
        MDataHandle meshBHandle = dataBlock.inputValue(meshB, &status);
        if (status) {
            meshBObject = meshBHandle.asMesh();
            meshBHandle.setClean();
        }
    } else {
        MDataHandle smoothLevelBHandle = dataBlock.inputValue(smoothLevelB, &status);
        if (status) smoothLevelBHandle.setClean();
        MDataHandle smoothMeshBHandle = dataBlock.inputValue(smoothMeshB, &status);
        if (status) {
            meshBObject = smoothMeshBHandle.asMesh();
            smoothMeshBHandle.setClean();
        }
    }

    MStatus statusA, statusB;
    MFnMesh meshAFn;
    MFnMesh meshBFn;
    const bool validA = !meshAObject.isNull() && (statusA = meshAFn.setObject(meshAObject)) &&
                        meshAFn.numPolygons() > 0 && meshAFn.numVertices() > 0;
    const bool validB = !meshBObject.isNull() && (statusB = meshBFn.setObject(meshBObject)) &&
                        meshBFn.numPolygons() > 0 && meshBFn.numVertices() > 0;

    struct ExtraMesh {
        MObject mesh;
        MMatrix offset;
        unsigned int logicalIndex;
        uint64_t stateHash;
    };
    std::vector<ExtraMesh> extras;
    if (validA) {
        MArrayDataHandle array = dataBlock.inputArrayValue(extraMeshesB, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        const unsigned int count = array.elementCount(&status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        for (unsigned int i = 0; i < count; ++i) {
            if (i > 0) {
                CHECK_MSTATUS_AND_RETURN_IT(array.next());
            }
            MDataHandle element = array.inputValue(&status);
            CHECK_MSTATUS_AND_RETURN_IT(status);
            const int mode = element.child(extraSmoothModeB).asInt();
            MObject mesh = element.child(mode ? extraSmoothMeshB : extraMeshB).asMesh();
            MFnMesh fn;
            if (mesh.isNull() || !fn.setObject(mesh) || fn.numPolygons() == 0 || fn.numVertices() == 0) {
                continue;
            }
            const MMatrix offset = element.child(extraOffsetMatrixB).asMatrix();
            const unsigned int index = array.elementIndex(&status);
            CHECK_MSTATUS_AND_RETURN_IT(status);
            extras.push_back({mesh, offset, index, hashCombine64(getVertexChecksum64(fn, offset), mode)});
        }
    }

    auto writeFaces = [&](const MObject& attr, const std::vector<int>& faces) -> MStatus {
        MIntArray ids;
        for (int face : faces) {
            CHECK_MSTATUS_AND_RETURN_IT(ids.append(face));
        }
        MFnIntArrayData arrayData;
        MObject value = arrayData.create(ids, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        MDataHandle handle = dataBlock.outputValue(attr, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        return handle.setMObject(value);
    };

    auto writeOutputsAndClean = [&](int chkA, int chkB, const std::vector<int>& facesA,
                                    const std::vector<int>& facesB,
                                    const std::vector<std::vector<int>>& extraFacesB) -> MStatus {
        CHECK_MSTATUS_AND_RETURN_IT(writeFaces(outIntersectedFacesA, facesA));
        CHECK_MSTATUS_AND_RETURN_IT(writeFaces(outIntersectedFacesB, facesB));
        MDataHandle checksumA = dataBlock.outputValue(vertexChecksumA, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        checksumA.set(chkA);
        checksumA.setClean();
        MDataHandle checksumB = dataBlock.outputValue(vertexChecksumB, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        checksumB.set(chkB);
        checksumB.setClean();
        MDataHandle intersected = dataBlock.outputValue(outputIntersected, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        intersected.set(!facesA.empty() || !facesB.empty() ||
                        std::any_of(extraFacesB.begin(), extraFacesB.end(),
                                    [](const std::vector<int>& faces) { return !faces.empty(); }));
        CHECK_MSTATUS_AND_RETURN_IT(dataBlock.setClean(outputIntersected));
        CHECK_MSTATUS_AND_RETURN_IT(dataBlock.setClean(outIntersectedFacesA));
        return dataBlock.setClean(outIntersectedFacesB);
    };

    // Disconnected, null, or empty mesh: clear stale viewport results immediately.
    if (!validA || (!self && !validB && extras.empty())) {
        if (isNormalContext) {
            {
                std::lock_guard<std::mutex> lock(stateMutex_);
                hitFacesA_.clear();
                hitFacesB_.clear();
                extraHitFacesB_.clear();
                extraEmbreeB_.clear();
                linePoints_.clear();
                lastRenderCheckA_ = 0;
                lastRenderCheckB_ = 0;
                lastKernelType_ = kernelVal;
                lastCollisionMode_ = modeVal;
                hasComputed_ = false;
            }
            MHWRender::MRenderer::setGeometryDrawDirty(thisMObject());
        }
        return writeOutputsAndClean(0, 0, {}, {}, {});
    }

    // Compute 64-bit geometry + transform checksums
    const uint64_t stateHashA = hashCombine64(getVertexChecksum64(meshAFn, offsetA), static_cast<uint64_t>(smoothModeAVal));
    const uint64_t stateHashB = !validB ? 0 : hashCombine64(getVertexChecksum64(meshBFn, offsetB), static_cast<uint64_t>(smoothModeBVal));

    // Helper for Octree / KDTree evaluation (pure local, no member mutation)
    auto runNonEmbreeKernel = [&](std::vector<int>& outA, std::vector<int>& outB) -> MStatus {
        outA.clear();
        outB.clear();

        std::shared_ptr<SpatialDivisionKernel> kernelA = createKernel(kernelVal);
        if (!kernelA) {
            MGlobal::displayError("Invalid kernel type");
            return MStatus::kFailure;
        }
        MBoundingBox bboxA = meshAFn.boundingBox();
        bboxA.transformUsing(offsetA);
        MStatus st = kernelA->build(meshAObject, bboxA, offsetA);
        CHECK_MSTATUS_AND_RETURN_IT(st);

        if (modeVal == 0) {
            return checkIntersections(meshBObject, kernelA, offsetB, outA, outB);
        } else if (modeVal == 1) {
            std::shared_ptr<SpatialDivisionKernel> kernelB = createKernel(kernelVal);
            if (!kernelB) {
                MGlobal::displayError("Invalid kernel type");
                return MStatus::kFailure;
            }
            MBoundingBox bboxB = meshBFn.boundingBox();
            bboxB.transformUsing(offsetB);
            st = kernelB->build(meshBObject, bboxB, offsetB);
            CHECK_MSTATUS_AND_RETURN_IT(st);

            K2KIntersection pairs = kernelA->intersectKernelKernel(*kernelB);
            std::unordered_set<int> setA;
            std::unordered_set<int> setB;
            setA.reserve(pairs.first.size());
            setB.reserve(pairs.second.size());
            for (const auto& tri : pairs.first) {
                setA.insert(tri.faceIndex);
            }
            for (const auto& tri : pairs.second) {
                setB.insert(tri.faceIndex);
            }
            outA.assign(setA.begin(), setA.end());
            outB.assign(setB.begin(), setB.end());
            return MStatus::kSuccess;
        }

        MGlobal::displayError("Invalid collision mode");
        return MStatus::kFailure;
    };

    std::unique_ptr<EmbreeKernel> localA, localB;
    std::vector<std::unique_ptr<EmbreeKernel>> localExtras;
    std::unique_lock<std::mutex> lock(stateMutex_, std::defer_lock);
    if (isNormalContext) {
        lock.lock();
    }
    auto& a = isNormalContext ? embreeA_ : localA;
    auto& b = isNormalContext ? embreeB_ : localB;
    auto& extraKernels = isNormalContext ? extraEmbreeB_ : localExtras;
    auto updateKernel = [](std::unique_ptr<EmbreeKernel>& kernel, MFnMesh& fn,
                           const MMatrix& offset, uint64_t hash) {
        if (!kernel) kernel = std::make_unique<EmbreeKernel>();
        return kernel->update(fn, offset, hash);
    };

    const bool previouslyComputed = isNormalContext && hasComputed_;
    if (isNormalContext) hasComputed_ = false;
    uint64_t checkA = stateHashA;
    uint64_t checkB = stateHashB;
    if (kernelVal == 0 || self || !extras.empty() || (validB && collectLines)) {
        status = updateKernel(a, meshAFn, offsetA, stateHashA);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        checkA = hashCombine64(checkA, a->topologyHash());
    }
    if (validB && (kernelVal == 0 || collectLines)) {
        status = updateKernel(b, meshBFn, offsetB, stateHashB);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        checkB = hashCombine64(checkB, b->topologyHash());
    }
    extraKernels.resize(extras.size());
    for (size_t i = 0; i < extras.size(); ++i) {
        auto& extra = extras[i];
        MFnMesh fn(extra.mesh, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        status = updateKernel(extraKernels[i], fn, extra.offset, extra.stateHash);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        checkB = hashCombine64(checkB, extra.logicalIndex);
        checkB = hashCombine64(checkB, extra.stateHash);
        checkB = hashCombine64(checkB, extraKernels[i]->topologyHash());
    }

    const uint64_t displayFlagsA =
        static_cast<uint64_t>(showA ? 1U : 0U) |
        (static_cast<uint64_t>(collectLines) << 1) |
        (static_cast<uint64_t>(self) << 2) |
        (static_cast<uint64_t>(static_cast<uint16_t>(kernelVal)) << 8) |
        (static_cast<uint64_t>(static_cast<uint16_t>(modeVal)) << 24);
    const uint64_t renderCheckA = hashCombine64(checkA, displayFlagsA);
    const uint64_t renderCheckB = (validB || !extras.empty()) ? hashCombine64(checkB, static_cast<uint64_t>(showB)) : 0;
    if (previouslyComputed && lastRenderCheckA_ == renderCheckA && lastRenderCheckB_ == renderCheckB) {
        hasComputed_ = true;
        return writeOutputsAndClean(foldChecksum64(renderCheckA), foldChecksum64(renderCheckB), hitFacesA_, hitFacesB_, extraHitFacesB_);
    }

    CacheKeyType key{checkA, checkB, kernelVal, modeVal, collectLines, self};
    CacheResultType res;
    if (!cache_.tryGet(key, res)) {
        auto* lines = collectLines ? &res.linePoints : nullptr;
        if (validB) {
            if (kernelVal == 0) {
                if (!a->collide(*b, res.facesA, res.facesB, lines)) return MStatus::kFailure;
            } else {
                if (collectLines && !a->collide(*b, res.facesA, res.facesB, lines)) return MStatus::kFailure;
                status = runNonEmbreeKernel(res.facesA, res.facesB);
                CHECK_MSTATUS_AND_RETURN_IT(status);
            }
        }
        res.extraFacesB.resize(extras.size());
        std::vector<int> pairFacesA;
        std::vector<glm::dvec3> pairLines;
        for (size_t i = 0; i < extras.size(); ++i) {
            if (!a->collide(*extraKernels[i], pairFacesA, res.extraFacesB[i], collectLines ? &pairLines : nullptr)) {
                return MStatus::kFailure;
            }
            res.facesA.insert(res.facesA.end(), pairFacesA.begin(), pairFacesA.end());
            res.linePoints.insert(res.linePoints.end(), pairLines.begin(), pairLines.end());
        }
        if (self) {
            std::vector<int> selfFacesA;
            if (!a->collideSelf(selfFacesA, collectLines ? &pairLines : nullptr)) return MStatus::kFailure;
            res.facesA.insert(res.facesA.end(), selfFacesA.begin(), selfFacesA.end());
            res.linePoints.insert(res.linePoints.end(), pairLines.begin(), pairLines.end());
        }
        for (auto* faces : {&res.facesA, &res.facesB}) {
            std::sort(faces->begin(), faces->end());
            faces->erase(std::unique(faces->begin(), faces->end()), faces->end());
        }
        cache_.put(key, res);
    }
    if (!isNormalContext) {
        return writeOutputsAndClean(foldChecksum64(checkA), foldChecksum64(checkB), res.facesA, res.facesB, res.extraFacesB);
    }

    status = writeOutputsAndClean(foldChecksum64(renderCheckA), foldChecksum64(renderCheckB), res.facesA, res.facesB, res.extraFacesB);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    hitFacesA_ = std::move(res.facesA);
    hitFacesB_ = std::move(res.facesB);
    extraHitFacesB_ = std::move(res.extraFacesB);
    linePoints_ = std::move(res.linePoints);
    lastRenderCheckA_ = renderCheckA;
    lastRenderCheckB_ = renderCheckB;
    lastKernelType_ = kernelVal;
    lastCollisionMode_ = modeVal;
    hasComputed_ = true;
    lock.unlock();
    MHWRender::MRenderer::setGeometryDrawDirty(thisMObject());

    return MStatus::kSuccess;
}


MStatus IntersectionMarkerNode::checkIntersections(
    const MObject &meshBObject,
    const std::shared_ptr<SpatialDivisionKernel>& kernel,
    const MMatrix& offset,
    std::vector<int>& outFacesA,
    std::vector<int>& outFacesB
) const {
    MStatus status;
    outFacesA.clear();
    outFacesB.clear();

    MFnMesh meshBFn(meshBObject, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    const int numPolygons = meshBFn.numPolygons(&status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    if (numPolygons <= 0) {
        return MStatus::kSuccess;
    }

    MIntArray triangleCounts;
    MIntArray triangleVertices;
    MPointArray vertexPositions;

    status = meshBFn.getTriangles(triangleCounts, triangleVertices);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    status = meshBFn.getPoints(vertexPositions, MSpace::kObject);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    if (static_cast<int>(triangleCounts.length()) < numPolygons) {
        return MStatus::kFailure;
    }

    std::vector<int> polygonTriangleOffsets(static_cast<size_t>(numPolygons), 0);
    for (int polygonIndex = 1; polygonIndex < numPolygons; ++polygonIndex) {
        const int previousTriangles = triangleCounts[static_cast<unsigned int>(polygonIndex - 1)];
        polygonTriangleOffsets[static_cast<size_t>(polygonIndex)] =
            polygonTriangleOffsets[static_cast<size_t>(polygonIndex - 1)] + previousTriangles * 3;
    }

    const unsigned int numVerts = vertexPositions.length();
    const unsigned int numTriVerts = triangleVertices.length();
    std::unordered_set<int> setA;
    std::unordered_set<int> setB;

    for (int polygonIndex = 0; polygonIndex < numPolygons; ++polygonIndex) {
        const int numTrianglesInPolygon = triangleCounts[static_cast<unsigned int>(polygonIndex)];
        const int triangleVerticesOffset = polygonTriangleOffsets[static_cast<size_t>(polygonIndex)];

        for (int triangleIndex = 0; triangleIndex < numTrianglesInPolygon; ++triangleIndex) {
            const unsigned int idxBase = static_cast<unsigned int>(triangleVerticesOffset + triangleIndex * 3);
            if (idxBase + 2 >= numTriVerts) {
                continue;
            }
            const int vertexId0 = triangleVertices[idxBase + 0];
            const int vertexId1 = triangleVertices[idxBase + 1];
            const int vertexId2 = triangleVertices[idxBase + 2];
            if (vertexId0 < 0 || vertexId1 < 0 || vertexId2 < 0 ||
                static_cast<unsigned int>(vertexId0) >= numVerts ||
                static_cast<unsigned int>(vertexId1) >= numVerts ||
                static_cast<unsigned int>(vertexId2) >= numVerts) {
                continue;
            }

            const MPoint p0 = vertexPositions[static_cast<unsigned int>(vertexId0)] * offset;
            const MPoint p1 = vertexPositions[static_cast<unsigned int>(vertexId1)] * offset;
            const MPoint p2 = vertexPositions[static_cast<unsigned int>(vertexId2)] * offset;
            TriangleData triangle(polygonIndex, triangleIndex, p0, p1, p2);

            std::vector<TriangleData> intersectedTriangles = kernel->intersectKernelTriangle(triangle);
            if (!intersectedTriangles.empty()) {
                setB.insert(polygonIndex);
                for (const TriangleData& hit : intersectedTriangles) {
                    setA.insert(hit.faceIndex);
                }
            }
        }
    }

    outFacesA.assign(setA.begin(), setA.end());
    outFacesB.assign(setB.begin(), setB.end());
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
    MPlug kernelPlug(thisMObject(), kernelType);
    short kernelValue = 0;
    kernelPlug.getValue(kernelValue);
    return createKernel(kernelValue);
}


MStatus IntersectionMarkerNode::getInputDagMesh(const MObject inputAttr, MFnMesh &outMesh) const
{
    MStatus status;
    MPlug inputMeshPlug(thisMObject(), inputAttr);
    MObject value = inputMeshPlug.asMObject(&status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    if (value.isNull()) {
        return MStatus::kFailure;
    }
    status = outMesh.setObject(value);
    return status;
}


MStatus IntersectionMarkerNode::getSmoothMode(const MObject inputAttr, int &outSmoothMode) const
{
    MStatus status;
    MPlug inputMeshPlug(thisMObject(), inputAttr);
    outSmoothMode = inputMeshPlug.asInt(&status);
    return status;
}


MStatus IntersectionMarkerNode::getOffsetMatrix(const MObject inputAttr, MMatrix &outMatrix) const
{
    MStatus status;
    MPlug inputMeshPlug(thisMObject(), inputAttr);
    MObject value = inputMeshPlug.asMObject(&status);
    if (!status || value.isNull()) {
        outMatrix = MMatrix::identity;
        return status;
    }
    MFnMatrixData data(value, &status);
    if (!status) {
        outMatrix = MMatrix::identity;
        return status;
    }
    outMatrix = data.matrix();
    return MStatus::kSuccess;
}


MStatus IntersectionMarkerNode::getChecksumA(int &outChecksum) const
{
    MStatus status;
    MPlug checksumPlug(thisMObject(), vertexChecksumA);
    outChecksum = checksumPlug.asInt(&status);
    return status;
}


MStatus IntersectionMarkerNode::getChecksumB(int &outChecksum) const
{
    MStatus status;
    MPlug checksumPlug(thisMObject(), vertexChecksumB);
    outChecksum = checksumPlug.asInt(&status);
    return status;
}


void IntersectionMarkerNode::getRenderChecksums(uint64_t& outCheckA, uint64_t& outCheckB) const
{
    std::lock_guard<std::mutex> lock(stateMutex_);
    outCheckA = lastRenderCheckA_;
    outCheckB = lastRenderCheckB_;
}


bool IntersectionMarkerNode::hasIntersectedFaces(bool showA, bool showB) const
{
    std::lock_guard<std::mutex> lock(stateMutex_);
    if (!hasComputed_) return false;
    return (showA && !hitFacesA_.empty()) ||
           (showB && (!hitFacesB_.empty() ||
                      std::any_of(extraHitFacesB_.begin(), extraHitFacesB_.end(),
                                  [](const std::vector<int>& faces) { return !faces.empty(); })));
}


bool IntersectionMarkerNode::buildDrawTrianglesFromEmbreeCache(
    bool showA,
    bool showB,
    MPointArray& outTrianglesA,
    MPointArray& outTrianglesB,
    MPointArray& outLines
) const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    if (!hasComputed_) return false;
    if (showB) {
        for (size_t i = 0; i < extraHitFacesB_.size(); ++i) {
            appendEmbreeCachedTriangles(*extraEmbreeB_[i], extraHitFacesB_[i], outTrianglesB);
        }
    }
    for (const auto& point : linePoints_) {
        outLines.append(MPoint(point.x, point.y, point.z));
    }
    if (lastKernelType_ != 0) return false;
    if (showA && !hitFacesA_.empty()) {
        appendEmbreeCachedTriangles(*embreeA_, hitFacesA_, outTrianglesA);
    }
    if (showB && !hitFacesB_.empty()) {
        appendEmbreeCachedTriangles(*embreeB_, hitFacesB_, outTrianglesB);
    }
    return true;
}


void IntersectionMarkerNode::copyIntersectedFaceIds(
    std::vector<int>& outFacesA,
    std::vector<int>& outFacesB
) const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    outFacesA = hitFacesA_;
    outFacesB = hitFacesB_;
}
