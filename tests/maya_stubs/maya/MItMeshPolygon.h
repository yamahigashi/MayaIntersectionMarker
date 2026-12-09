#pragma once
#include "MObject.h"
#include "MPointArray.h"
#include "MIntArray.h"
#include "MSpace.h"
class MItMeshPolygon {
    const TestMeshData* mesh;
    size_t idx = 0;
public:
    MItMeshPolygon(const MObject& obj) : mesh(obj.mesh), idx(0) {}
    bool isDone() const { return !mesh || idx >= mesh->faces.size(); }
    void next() { ++idx; }
    int index() const { return (int)idx; }
    void numTriangles(int& n) const { n = (int)mesh->faces[idx].tris.size(); }
    void getTriangle(int triIdx, MPointArray& pts, MIntArray& verts, MSpace::Space = MSpace::kObject) const {
        pts.clear();
        const auto& t = mesh->faces[idx].tris[triIdx];
        pts.append(t[0]); pts.append(t[1]); pts.append(t[2]);
        verts.data = {0, 1, 2};
    }
};
