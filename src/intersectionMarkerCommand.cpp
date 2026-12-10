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

    syntax.setObjectType(MSyntax::kSelectionList, 1);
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

    meshes_.resize(selection.length());
    for (unsigned int i = 0; i < selection.length(); ++i) {
        status = selection.getDagPath(i, meshes_[i]);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        if (!resolveNonIntermediateMeshShape(meshes_[i])) {
            MGlobal::displayError("Must select a mesh.");
            return MStatus::kFailure;
        }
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

    MFnDependencyNode markerNodeFn(this->markerNode, &status);
    if (!status) return rollbackOnFailure(status);

    auto connectMesh = [&](const MDagPath& path, const char* suffix, const MPlug* element) -> MStatus {
        MStatus st;
        MFnDagNode meshFn(path, &st);
        CHECK_MSTATUS_AND_RETURN_IT(st);
        auto connect = [&](const char* sourceName, const char* targetName, MObject& child, bool instanced) -> MStatus {
            MPlug source = meshFn.findPlug(sourceName, false, &st);
            CHECK_MSTATUS_AND_RETURN_IT(st);
            if (instanced) {
                source = source.elementByLogicalIndex(path.instanceNumber(), &st);
                CHECK_MSTATUS_AND_RETURN_IT(st);
            }
            MPlug target = element ? element->child(child, &st) : markerNodeFn.findPlug(MString(targetName) + suffix, false, &st);
            CHECK_MSTATUS_AND_RETURN_IT(st);
            return dgMod_.connect(source, target);
        };
        st = connect("outMesh", "inMesh", IntersectionMarkerNode::extraMeshB, false);
        CHECK_MSTATUS_AND_RETURN_IT(st);
        st = connect("outSmoothMesh", "inSmoothMesh", IntersectionMarkerNode::extraSmoothMeshB, false);
        CHECK_MSTATUS_AND_RETURN_IT(st);
        st = connect("displaySmoothMesh", "smoothMode", IntersectionMarkerNode::extraSmoothModeB, false);
        CHECK_MSTATUS_AND_RETURN_IT(st);
        st = connect("smoothLevel", "smoothLevel", IntersectionMarkerNode::extraSmoothLevelB, false);
        CHECK_MSTATUS_AND_RETURN_IT(st);
        return connect("worldMatrix", "offsetMatrix", IntersectionMarkerNode::extraOffsetMatrixB, true);
    };

    for (unsigned int i = 0; i < meshes_.size(); ++i) {
        if (i < 2) {
            status = connectMesh(meshes_[i], i == 0 ? "A" : "B", nullptr);
        } else {
            MPlug array(this->markerNode, IntersectionMarkerNode::extraMeshesB);
            MPlug element = array.elementByLogicalIndex(i - 2, &status);
            if (!status) return rollbackOnFailure(status);
            status = connectMesh(meshes_[i], "", &element);
        }
        if (!status) return rollbackOnFailure(status);
    }
    if (meshes_.size() == 1) {
        MPlug mode = markerNodeFn.findPlug(IntersectionMarkerNode::selfIntersection, false, &status);
        if (!status) return rollbackOnFailure(status);
        status = dgMod_.newPlugValueBool(mode, true);
        if (!status) return rollbackOnFailure(status);
    }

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
