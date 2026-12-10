#pragma once
#include "MObject.h"
#include "MIntArray.h"
#include "MPointArray.h"
#include "MPoint.h"
#include "MVector.h"
#include "MStatus.h"
#include "MSpace.h"
#include <vector>

class MFnMesh {
    const TestMeshData* mesh = nullptr;
    mutable std::vector<float> flatRawPts;
public:
    MFnMesh() = default;
    MFnMesh(const MObject& obj, MStatus* st = nullptr) : mesh(obj.mesh) {
        if (st) *st = mesh ? MS::kSuccess : MS::kFailure;
    }

    int numVertices(MStatus* st = nullptr) const {
        if (st) *st = mesh ? MS::kSuccess : MS::kFailure;
        if (!mesh) return 0;
        int n = 0;
        for (const auto& f : mesh->faces) n += (int)f.tris.size() * 3;
        return n;
    }

    int numPolygons() const {
        return mesh ? (int)mesh->faces.size() : 0;
    }

    int numFaceVertices() const {
        return numVertices();
    }

    MStatus getVertices(MIntArray& vertexCount, MIntArray& vertexList) const {
        vertexCount.data.clear();
        vertexList.data.clear();
        if (!mesh) return MS::kFailure;
        int vIdx = 0;
        for (const auto& f : mesh->faces) {
            const int n = (int)f.tris.size() * 3;
            vertexCount.append(n);
            for (int k = 0; k < n; ++k) {
                vertexList.append(vIdx++);
            }
        }
        return MS::kSuccess;
    }

    MStatus getTriangles(MIntArray& triangleCounts, MIntArray& triangleVertices) const {
        triangleCounts.data.clear();
        triangleVertices.data.clear();
        if (!mesh) return MS::kFailure;
        int vIdx = 0;
        for (const auto& f : mesh->faces) {
            triangleCounts.append((int)f.tris.size());
            for (size_t t = 0; t < f.tris.size(); ++t) {
                triangleVertices.append(vIdx++);
                triangleVertices.append(vIdx++);
                triangleVertices.append(vIdx++);
            }
        }
        return MS::kSuccess;
    }

    const float* getRawPoints(MStatus* st = nullptr) const {
        if (!mesh) {
            if (st) *st = MS::kFailure;
            return nullptr;
        }
        flatRawPts.clear();
        for (const auto& f : mesh->faces) {
            for (const auto& t : f.tris) {
                for (int i = 0; i < 3; ++i) {
                    flatRawPts.push_back((float)t[i].x);
                    flatRawPts.push_back((float)t[i].y);
                    flatRawPts.push_back((float)t[i].z);
                }
            }
        }
        if (st) *st = MS::kSuccess;
        return flatRawPts.empty() ? nullptr : flatRawPts.data();
    }

    MStatus getPoints(MPointArray& pts, MSpace::Space = MSpace::kObject) const {
        pts.clear();
        if (!mesh) return MS::kFailure;
        for (const auto& f : mesh->faces) {
            for (const auto& t : f.tris) {
                pts.append(t[0]);
                pts.append(t[1]);
                pts.append(t[2]);
            }
        }
        return MS::kSuccess;
    }

    MStatus getPolygonVertices(unsigned int, MIntArray&) { return MS::kSuccess; }
    MStatus getPoint(int, MPoint&, MSpace::Space = MSpace::kObject) { return MS::kSuccess; }
    MStatus getVertexNormal(int, bool, MVector&, MSpace::Space = MSpace::kObject) { return MS::kSuccess; }
    MStatus setPoint(int, const MPoint&, MSpace::Space = MSpace::kObject) { return MS::kSuccess; }
};
