/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/
#include "intersectionMarkerNode.h"
#include "intersectionMarkerCommand.h"

#include <string>

#include <maya/MDagPath.h>
#include <maya/MString.h>
#include <maya/MSyntax.h>
#include <maya/MArgDatabase.h>
#include <maya/MArgList.h>
#include <maya/MSelectionList.h>
#include <maya/MDGModifier.h>
#include <maya/MDagModifier.h>
#include <maya/MFnDependencyNode.h>
#include <maya/MFnDagNode.h>
#include <maya/MFnAttribute.h>
#include <maya/MGlobal.h>

#include <maya/MFnMesh.h>
#include <maya/MPlug.h>


IntersectionMarkerCommand::IntersectionMarkerCommand()
    : markerNode(MObject::kNullObj)
    , xformNode(MObject::kNullObj)
    , modifiersReady_(false)
    , undoable_(false)
{
}

IntersectionMarkerCommand::~IntersectionMarkerCommand() {}


void* IntersectionMarkerCommand::creator()
{
    return new IntersectionMarkerCommand();
}


MSyntax IntersectionMarkerCommand::getSyntax()
{
    MSyntax syntax;

    syntax.setObjectType(MSyntax::kSelectionList, 2, 2);
    syntax.useSelectionAsDefault(true);

    syntax.enableQuery(false);
    syntax.enableEdit(false);

    return syntax;
}


namespace {

bool resolveNonIntermediateMeshShape(MDagPath& path)
{
    if (path.node().hasFn(MFn::kMesh))
    {
        MFnDagNode dagFn(path);
        return !dagFn.isIntermediateObject();
    }

    unsigned int numShapes = 0;
    if (!path.numberOfShapesDirectlyBelow(numShapes) || numShapes == 0)
    {
        return false;
    }

    for (unsigned int i = 0; i < numShapes; ++i)
    {
        MDagPath shapePath = path;
        if (!shapePath.extendToShapeDirectlyBelow(i))
        {
            continue;
        }
        if (!shapePath.node().hasFn(MFn::kMesh))
        {
            continue;
        }
        MFnDagNode dagFn(shapePath);
        if (!dagFn.isIntermediateObject())
        {
            path = shapePath;
            return true;
        }
    }
    return false;
}

} // namespace

MStatus IntersectionMarkerCommand::doIt(const MArgList& argList)
{
    MStatus status;
    MArgDatabase argsData(syntax(), argList, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    MSelectionList selection;
    status = argsData.getObjects(selection);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    status = selection.getDagPath(0, this->meshA);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    status = selection.getDagPath(1, this->meshB);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    if (!resolveNonIntermediateMeshShape(this->meshA) || !resolveNonIntermediateMeshShape(this->meshB))
    {
        MGlobal::displayError("Must select a mesh.");
        return MStatus::kFailure;
    }

    return redoIt();
}

MStatus IntersectionMarkerCommand::redoIt()
{
    if (this->modifiersReady_)
    {
        MStatus status = this->dagMod_.doIt();
        CHECK_MSTATUS_AND_RETURN_IT(status);

        status = this->dgMod_.doIt();
        if (!status)
        {
            this->dagMod_.undoIt();
            return status;
        }

        this->setResult(MFnDependencyNode(this->markerNode).name());
        return MStatus::kSuccess;
    }

    MStatus status;
    this->xformNode = this->dagMod_.createNode(IntersectionMarkerNode::NODE_ID, MObject::kNullObj, &status);
    if (!status)
    {
        MString errorMsg = status.errorString();
        MGlobal::displayError(errorMsg);
        return MStatus::kFailure;
    }

    status = this->dagMod_.renameNode(this->xformNode, "intersectionMarkerXform");
    if (!status)
    {
        this->xformNode = MObject::kNullObj;
        return status;
    }

    status = this->dagMod_.doIt();
    if (!status)
    {
        this->xformNode = MObject::kNullObj;
        return status;
    }

    this->markerNode = MFnDagNode(this->xformNode).child(0, &status);
    if (!status || this->markerNode.isNull())
    {
        this->dagMod_.undoIt();
        this->markerNode = MObject::kNullObj;
        this->xformNode = MObject::kNullObj;
        return status ? MStatus::kFailure : status;
    }

    auto rollbackOnFailure = [this](MStatus err) -> MStatus {
        this->dagMod_.undoIt();
        this->markerNode = MObject::kNullObj;
        this->xformNode = MObject::kNullObj;
        return err;
    };

    // input meshes
    MFnMesh meshFnA(this->meshA, &status);
    if (!status) return rollbackOnFailure(status);
    MFnMesh meshFnB(this->meshB, &status);
    if (!status) return rollbackOnFailure(status);

    MFnDependencyNode meshDepA(meshFnA.object(), &status);
    if (!status) return rollbackOnFailure(status);
    MFnDependencyNode meshDepB(meshFnB.object(), &status);
    if (!status) return rollbackOnFailure(status);

    MFnDependencyNode markerNodeFn(this->markerNode, &status);
    if (!status) return rollbackOnFailure(status);

    MPlug meshAPlug = meshDepA.findPlug("outMesh", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug meshBPlug = meshDepB.findPlug("outMesh", false, &status);
    if (!status) return rollbackOnFailure(status);

    MPlug markerInMeshAPlug = markerNodeFn.findPlug("inMeshA", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug markerInMeshBPlug = markerNodeFn.findPlug("inMeshB", false, &status);
    if (!status) return rollbackOnFailure(status);

    status = this->dgMod_.connect(meshAPlug, markerInMeshAPlug);
    if (!status) return rollbackOnFailure(status);
    status = this->dgMod_.connect(meshBPlug, markerInMeshBPlug);
    if (!status) return rollbackOnFailure(status);

    // smooth meshes Subdivision
    MPlug smoothMeshAPlug = meshDepA.findPlug("outSmoothMesh", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug smoothMeshBPlug = meshDepB.findPlug("outSmoothMesh", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug smoothModeAPlug = meshDepA.findPlug("displaySmoothMesh", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug smoothModeBPlug = meshDepB.findPlug("displaySmoothMesh", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug smoothLevelAPlug = meshDepA.findPlug("smoothLevel", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug smoothLevelBPlug = meshDepB.findPlug("smoothLevel", false, &status);
    if (!status) return rollbackOnFailure(status);

    MPlug markerInSmoothMeshAPlug = markerNodeFn.findPlug("inSmoothMeshA", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug markerInSmoothMeshBPlug = markerNodeFn.findPlug("inSmoothMeshB", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug markerSmoothModeAPlug = markerNodeFn.findPlug("smoothModeA", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug markerSmoothModeBPlug = markerNodeFn.findPlug("smoothModeB", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug markerSmoothLevelAPlug = markerNodeFn.findPlug("smoothLevelA", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug markerSmoothLevelBPlug = markerNodeFn.findPlug("smoothLevelB", false, &status);
    if (!status) return rollbackOnFailure(status);

    status = this->dgMod_.connect(smoothMeshAPlug, markerInSmoothMeshAPlug);
    if (!status) return rollbackOnFailure(status);
    status = this->dgMod_.connect(smoothMeshBPlug, markerInSmoothMeshBPlug);
    if (!status) return rollbackOnFailure(status);
    status = this->dgMod_.connect(smoothModeAPlug, markerSmoothModeAPlug);
    if (!status) return rollbackOnFailure(status);
    status = this->dgMod_.connect(smoothModeBPlug, markerSmoothModeBPlug);
    if (!status) return rollbackOnFailure(status);
    status = this->dgMod_.connect(smoothLevelAPlug, markerSmoothLevelAPlug);
    if (!status) return rollbackOnFailure(status);
    status = this->dgMod_.connect(smoothLevelBPlug, markerSmoothLevelBPlug);
    if (!status) return rollbackOnFailure(status);

    // offset matrix (worldMatrix handles nested hierarchies and instanced shapes)
    MPlug worldMatrixArrayA = MFnDagNode(this->meshA).findPlug("worldMatrix", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug meshAMatrixPlug = worldMatrixArrayA.elementByLogicalIndex(this->meshA.instanceNumber(), &status);
    if (!status) return rollbackOnFailure(status);

    MPlug worldMatrixArrayB = MFnDagNode(this->meshB).findPlug("worldMatrix", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug meshBMatrixPlug = worldMatrixArrayB.elementByLogicalIndex(this->meshB.instanceNumber(), &status);
    if (!status) return rollbackOnFailure(status);

    MPlug markerOffsetAPlug = markerNodeFn.findPlug("offsetMatrixA", false, &status);
    if (!status) return rollbackOnFailure(status);
    MPlug markerOffsetBPlug = markerNodeFn.findPlug("offsetMatrixB", false, &status);
    if (!status) return rollbackOnFailure(status);

    status = this->dgMod_.connect(meshAMatrixPlug, markerOffsetAPlug);
    if (!status) return rollbackOnFailure(status);
    status = this->dgMod_.connect(meshBMatrixPlug, markerOffsetBPlug);
    if (!status) return rollbackOnFailure(status);

    status = this->dgMod_.doIt();
    if (!status) return rollbackOnFailure(status);

    this->modifiersReady_ = true;
    this->undoable_ = true;

    this->setResult(markerNodeFn.name());
    return MStatus::kSuccess;
}


MStatus IntersectionMarkerCommand::undoIt()
{
    if (!this->modifiersReady_)
    {
        return MStatus::kSuccess;
    }

    MStatus status = this->dgMod_.undoIt();
    CHECK_MSTATUS_AND_RETURN_IT(status);

    status = this->dagMod_.undoIt();
    CHECK_MSTATUS_AND_RETURN_IT(status);

    return MStatus::kSuccess;
}


bool IntersectionMarkerCommand::isUndoable() const
{
    return this->undoable_;
}
