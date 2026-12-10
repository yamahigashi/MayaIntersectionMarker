/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/
#pragma once

#include <maya/MDagModifier.h>
#include <maya/MDagPath.h>
#include <maya/MDGModifier.h>
#include <maya/MPxCommand.h>
#include <maya/MSyntax.h>
#include <maya/MStatus.h>


class IntersectionMarkerCommand : public MPxCommand
{
public:
                        IntersectionMarkerCommand();
                        ~IntersectionMarkerCommand() override;

    static void*        creator();
    static MSyntax      getSyntax();

    MStatus             doIt(const MArgList& argList) override;
    MStatus             redoIt() override;
    MStatus             undoIt() override;

    bool                isUndoable() const override;
    virtual bool        hasSyntax()  const { return true; }
    
public:
    static MString      COMMAND_NAME;

private:    
    MDagPath            meshA;
    MDagPath            meshB;
    MObject             markerNode;
    MObject             xformNode;
    MDagModifier        dagMod_;
    MDGModifier         dgMod_;
    bool                selfIntersection_ = false;
    bool                modifiersReady_;
    bool                undoable_;
};
