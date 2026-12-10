/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/

#include "intersectionMarkerNode.h"
#include "intersectionMarkerData.h"
#include "intersectionMarkerDrawOverride.h"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <maya/MGlobal.h>
#include <maya/MFnDependencyNode.h>
#include <maya/MFnMesh.h>
#include <maya/MDagPath.h>
#include <maya/MEventMessage.h>
#include <maya/MViewport2Renderer.h>


#define CHECK_MSTATUS_AND_RETURN_DATA(errorMessage) \
    do { \
        if (!status) { \
            MGlobal::displayInfo(errorMessage); \
            return data; \
        } \
    } while (0)


IntersectionMarkerDrawOverride::IntersectionMarkerDrawOverride(const MObject& obj)
    : MHWRender::MPxDrawOverride(obj, NULL, /* isAlwaysDirty= */ false)
    , fNode(obj)
{
    fModelEditorChangedCbId = MEventMessage::addEventCallback(
        "modelEditorChanged",
        OnModelEditorChanged,
        this
    );
}

IntersectionMarkerDrawOverride::~IntersectionMarkerDrawOverride()
{
    if (fModelEditorChangedCbId != 0)
    {
        MMessage::removeCallback(fModelEditorChangedCbId);
        fModelEditorChangedCbId = 0;
    }
}


void IntersectionMarkerDrawOverride::OnModelEditorChanged(void *clientData)
{
    IntersectionMarkerDrawOverride *ovr = static_cast<IntersectionMarkerDrawOverride*>(clientData);
    if (ovr) {
        MHWRender::MRenderer::setGeometryDrawDirty(ovr->fNode);
    }
}


MHWRender::DrawAPI IntersectionMarkerDrawOverride::supportedDrawAPIs() const
{
    return MHWRender::kAllDevices;
}

MUserData* IntersectionMarkerDrawOverride::prepareForDraw(
    const MDagPath& objPath,
    const MDagPath& cameraPath,
    const MHWRender::MFrameContext& frameContext,
    MUserData* oldData)
{
    MStatus status;

    IntersectionMarkerData* data = dynamic_cast<IntersectionMarkerData*>(oldData);
    if (!data) {
        data = new IntersectionMarkerData();
    }

    MObject drawNode = objPath.node(&status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: objPath.node is null");

    MFnDependencyNode depNodeFn(drawNode, &status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: depNodeFn is null");

    const IntersectionMarkerNode* node = static_cast<const IntersectionMarkerNode*>(depNodeFn.userNode());
    if (!node) {
        return data;
    }

    // Trigger DG compute() if inputs are dirty.
    int dummyCheckA = 0;
    const bool self = MPlug(drawNode, node->selfIntersection).asBool(&status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: selfIntersection read failed");
    status = node->getChecksumA(dummyCheckA);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: getChecksumA failed");
    if (!self) {
        int dummyCheckB = 0;
        status = node->getChecksumB(dummyCheckB);
        CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: getChecksumB failed");
    }

    auto readColor = [&](const MObject& attr, MColor& color) -> MStatus {
        MStatus result;
        MPlug plug = depNodeFn.findPlug(attr, false, &result);
        CHECK_MSTATUS_AND_RETURN_IT(result);
        for (unsigned int i = 0; i < 3; ++i) {
            MPlug child = plug.child(i, &result);
            CHECK_MSTATUS_AND_RETURN_IT(result);
            color[i] = child.asFloat(&result);
            CHECK_MSTATUS_AND_RETURN_IT(result);
        }
        return MS::kSuccess;
    };
    status = readColor(node->colorA, data->colorA);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: colorA read failed");
    status = readColor(node->colorB, data->colorB);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: colorB read failed");
    status = readColor(node->contourColor, data->contourColor);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: contourColor read failed");
    MPlug opacityPlug = depNodeFn.findPlug(node->opacity, false, &status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: opacity plug missing");
    const float opacity = opacityPlug.asFloat(&status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: opacity read failed");
    MPlug contourLineWidthPlug = depNodeFn.findPlug(node->contourLineWidth, false, &status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: contourLineWidth plug missing");
    data->contourLineWidth = contourLineWidthPlug.asFloat(&status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: contourLineWidth read failed");
    MPlug xrayModePlug = depNodeFn.findPlug(node->xrayMode, false, &status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: xrayMode plug missing");
    data->xrayMode = xrayModePlug.asBool(&status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: xrayMode read failed");
    MPlug showContourLinesPlug = depNodeFn.findPlug(node->showContourLines, false, &status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: showContourLines plug missing");
    data->showContourLines = showContourLinesPlug.asBool(&status);
    CHECK_MSTATUS_AND_RETURN_DATA("prepareForDraw: showContourLines read failed");
    data->colorA.a = opacity;
    data->colorB.a = opacity;
    data->contourColor.a = 1.0f;

    // Compare full 64-bit render checksums (thread-safe snapshot).
    uint64_t checkSumA = 0;
    uint64_t checkSumB = 0;
    node->getRenderChecksums(checkSumA, checkSumB);
    if (data->hasPrevChecksum && checkSumA == data->prevChecksumA && checkSumB == data->prevChecksumB) {
        return data;
    }

    data->trianglesA.clear();
    data->trianglesB.clear();
    data->lines.clear();

    data->hasPrevChecksum = true;
    data->prevChecksumA = checkSumA;
    data->prevChecksumB = checkSumB;

    MPlug showMeshAPlug = depNodeFn.findPlug("showMeshA", false, &status);
    const bool showMeshA = status ? showMeshAPlug.asBool() : true;
    MPlug showMeshBPlug = depNodeFn.findPlug("showMeshB", false, &status);
    const bool showMeshB = !self && (status ? showMeshBPlug.asBool() : true);

    const bool primaryTrianglesCached = node->buildDrawTrianglesFromEmbreeCache(
        showMeshA, showMeshB, data->trianglesA, data->trianglesB, data->lines);
    if (primaryTrianglesCached || !node->hasIntersectedFaces(showMeshA, showMeshB)) {
        return data;
    }

    // Fallback path for Octree / KDTree kernels.
    std::vector<int> facesA;
    std::vector<int> facesB;
    node->copyIntersectedFaceIds(facesA, facesB);

    if (showMeshA && !facesA.empty()) {
        int smoothModeA = 0;
        node->getSmoothMode(node->smoothModeA, smoothModeA);
        MFnMesh meshAFn;
        status = node->getInputDagMesh(smoothModeA == 0 ? node->meshA : node->smoothMeshA, meshAFn);
        if (status) {
            MMatrix outMatrixA;
            node->getOffsetMatrix(node->offsetMatrixA, outMatrixA);
            addIntersectedVertices(meshAFn, data->trianglesA, facesA, outMatrixA);
        }
    }

    if (showMeshB && !facesB.empty()) {
        int smoothModeB = 0;
        node->getSmoothMode(node->smoothModeB, smoothModeB);
        MFnMesh meshBFn;
        status = node->getInputDagMesh(smoothModeB == 0 ? node->meshB : node->smoothMeshB, meshBFn);
        if (status) {
            MMatrix outMatrixB;
            node->getOffsetMatrix(node->offsetMatrixB, outMatrixB);
            addIntersectedVertices(meshBFn, data->trianglesB, facesB, outMatrixB);
        }
    }

    return data;
}


MStatus IntersectionMarkerDrawOverride::addIntersectedVertices(
    const MFnMesh& meshFn,
    MPointArray& triangles,
    const std::vector<int>& intersectedFaceIds,
    const MMatrix& offsetMatrix
) {
    if (intersectedFaceIds.empty()) {
        return MStatus::kSuccess;
    }

    MStatus status;
    const int numPolygons = meshFn.numPolygons(&status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    if (numPolygons <= 0) {
        return MStatus::kSuccess;
    }

    MIntArray triangleCounts;
    MIntArray triangleVertices;
    MPointArray vertexPositions;

    status = meshFn.getTriangles(triangleCounts, triangleVertices);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    status = meshFn.getPoints(vertexPositions, MSpace::kObject);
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

    for (const int faceId : intersectedFaceIds) {
        if (faceId < 0 || faceId >= numPolygons) {
            continue;
        }
        const int numTrianglesInPolygon = triangleCounts[static_cast<unsigned int>(faceId)];
        const int triangleVerticesOffset = polygonTriangleOffsets[static_cast<size_t>(faceId)];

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

            const MPoint p0 = vertexPositions[static_cast<unsigned int>(vertexId0)] * offsetMatrix;
            const MPoint p1 = vertexPositions[static_cast<unsigned int>(vertexId1)] * offsetMatrix;
            const MPoint p2 = vertexPositions[static_cast<unsigned int>(vertexId2)] * offsetMatrix;

            // Compute world-space unit normal so rotated/flipped meshes never offset inward.
            MVector worldNormal = (p1 - p0) ^ (p2 - p0);
            const double len = worldNormal.length();
            if (len > 1e-12) {
                worldNormal *= (0.001 / len);
            } else {
                worldNormal = MVector::zero;
            }

            triangles.append(p0 + worldNormal);
            triangles.append(p1 + worldNormal);
            triangles.append(p2 + worldNormal);
        }
    }

    return MStatus::kSuccess;
}


void IntersectionMarkerDrawOverride::addUIDrawables(
    const MDagPath& objPath,
    MHWRender::MUIDrawManager& drawManager,
    const MHWRender::MFrameContext& frameContext,
    const MUserData* data)
{
    const IntersectionMarkerData* markerData = dynamic_cast<const IntersectionMarkerData*>(data);
    if (!markerData) {
        return;
    }

    const bool hasLines = markerData->showContourLines && markerData->lines.length() > 0;
    if (!markerData->trianglesA.length() && !markerData->trianglesB.length() && !hasLines) {
        return;
    }

    drawManager.beginDrawable(MHWRender::MUIDrawManager::kNonSelectable);
    if (markerData->xrayMode) drawManager.beginDrawInXray();
    if (markerData->trianglesA.length()) {
        drawManager.setColor(markerData->colorA);
        drawManager.mesh(MHWRender::MUIDrawManager::kTriangles, markerData->trianglesA);
    }
    if (markerData->trianglesB.length()) {
        drawManager.setColor(markerData->colorB);
        drawManager.mesh(MHWRender::MUIDrawManager::kTriangles, markerData->trianglesB);
    }
    if (hasLines) {
        drawManager.setColor(markerData->contourColor);
        drawManager.setLineStyle(MHWRender::MUIDrawManager::kSolid);
        drawManager.setLineWidth(markerData->contourLineWidth);
        drawManager.mesh(MHWRender::MUIDrawManager::kLines, markerData->lines);
    }
    if (markerData->xrayMode) drawManager.endDrawInXray();
    drawManager.endDrawable();
}
