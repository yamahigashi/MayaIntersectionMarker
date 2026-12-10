#pragma once
#include "MPoint.h"
#include <vector>
#include <array>
#include <optional>

struct TestMeshData {
    struct Face {
        std::vector<std::array<MPoint, 3>> tris;
    };
    std::vector<Face> faces;

    struct IndexedFace {
        std::vector<int> polygon;
        std::vector<std::array<int, 3>> triangles;
    };
    struct IndexedMesh {
        std::vector<MPoint> vertices;
        std::vector<IndexedFace> faces;
    };
    std::optional<IndexedMesh> indexed;

};

class MObject {
public:
    const TestMeshData* mesh = nullptr;
    MObject() = default;
    explicit MObject(const TestMeshData* m) : mesh(m) {}
};
