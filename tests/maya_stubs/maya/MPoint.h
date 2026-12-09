#pragma once
#include "MVector.h"
#include "MMatrix.h"
class MPoint {
public:
    double x = 0, y = 0, z = 0, w = 1;
    MPoint() = default;
    MPoint(double x_, double y_, double z_, double w_ = 1.0) : x(x_), y(y_), z(z_), w(w_) {}
    MPoint(const MVector& v) : x(v.x), y(v.y), z(v.z), w(1.0) {}
    operator MVector() const { return MVector(x, y, z); }
    double& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    MPoint operator+(const MPoint& o) const { return {x + o.x, y + o.y, z + o.z}; }
    MPoint operator+(const MVector& o) const { return {x + o.x, y + o.y, z + o.z}; }
    MVector operator-(const MPoint& o) const { return {x - o.x, y - o.y, z - o.z}; }
    MPoint operator/(double s) const { return {x / s, y / s, z / s}; }
    MPoint& operator+=(const MVector& o) { x += o.x; y += o.y; z += o.z; return *this; }
    MPoint operator*(const MMatrix& m) const {
        return {
            x * m[0][0] + y * m[1][0] + z * m[2][0] + m[3][0],
            x * m[0][1] + y * m[1][1] + z * m[2][1] + m[3][1],
            x * m[0][2] + y * m[1][2] + z * m[2][2] + m[3][2]
        };
    }
};
inline MVector operator-(const MVector& a, const MPoint& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
