/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/
#pragma once

#include "SpatialDivisionKernel.h"
#include "intersectionMarkerData.h"

#include <cstdint>
#include <string>
#include <vector>

#include <maya/MGlobal.h>
#include <maya/MDagPath.h>
#include <maya/MDataHandle.h>
#include <maya/MFnDependencyNode.h>
#include <maya/MMatrix.h>
#include <maya/MObject.h>
#include <maya/MPlug.h>
#include <maya/MString.h>
#include <maya/MTypeId.h>
#include <maya/MMessage.h>

// Viewport 2.0
#include <maya/M3dView.h>
#include <maya/MDrawRegistry.h>
#include <maya/MPxDrawOverride.h>
#include <maya/MUserData.h>
#include <maya/MHWGeometryUtilities.h>


class IntersectionMarkerDrawOverride : public MHWRender::MPxDrawOverride
{
public:
    static MHWRender::MPxDrawOverride* Creator(const MObject& obj)
    {
        return new IntersectionMarkerDrawOverride(obj);
    }
    ~IntersectionMarkerDrawOverride() override;

    MHWRender::DrawAPI supportedDrawAPIs() const override;

    // Draw vertices are already in world space; return identity so moving/grouping
    // the marker transform never double-transforms the overlay geometry.
    MMatrix transform(const MDagPath& objPath, const MDagPath& cameraPath) const override
    {
        return MMatrix::identity;
    }

    MUserData* prepareForDraw(
        const MDagPath& objPath,
        const MDagPath& cameraPath,
        const MHWRender::MFrameContext& frameContext,
        MUserData* oldData) override;

    void addUIDrawables(
        const MDagPath& objPath,
        MHWRender::MUIDrawManager& drawManager,
        const MHWRender::MFrameContext& frameContext,
        const MUserData* data) override;

    bool hasUIDrawables() const override { return true; }
    bool isBounded(const MDagPath& objPath, const MDagPath& cameraPath) const override { return false; }

public:
    MObject     fNode;
    MCallbackId fModelEditorChangedCbId;

private:
    explicit IntersectionMarkerDrawOverride(const MObject& obj);
    static void OnModelEditorChanged(void *clientData);

    MStatus addIntersectedVertices(
        const MFnMesh& meshFn,
        IntersectionMarkerData* data,
        const std::vector<int>& intersectedFaceIds,
        const MMatrix& offsetMatrix
    );

    bool hasPrevChecksum = false;
    uint64_t prevChecksumA = 0;
    uint64_t prevChecksumB = 0;
};
