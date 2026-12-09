#pragma once
#include "MObject.h"
#include "MIntArray.h"
#include "MPoint.h"
#include "MSpace.h"
using uint = unsigned int;
class MItMeshVertex {
public:
    MItMeshVertex(const MObject&) {}
    bool isDone() const { return true; }
    int index() const { return 0; }
    void getConnectedVertices(MIntArray&) {}
    MPoint position(MSpace::Space = MSpace::kObject) const { return {}; }
    void next() {}
};
