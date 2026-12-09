#pragma once
#include "MPoint.h"
#include <vector>
#include <array>

struct TestMeshData {
    struct Face {
        std::vector<std::array<MPoint, 3>> tris;
    };
    std::vector<Face> faces;
};

class MObject {
public:
    const TestMeshData* mesh = nullptr;
    MObject() = default;
    explicit MObject(const TestMeshData* m) : mesh(m) {}
};
