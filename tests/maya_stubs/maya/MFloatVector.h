#pragma once
class MFloatVector {
public:
    float x = 0, y = 0, z = 0;
    MFloatVector() = default;
    MFloatVector(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    MFloatVector(const double* row) : x((float)row[0]), y((float)row[1]), z((float)row[2]) {}
};
