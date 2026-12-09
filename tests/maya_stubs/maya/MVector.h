#pragma once
#include <cmath>
class MVector {
public:
    double x = 0, y = 0, z = 0;
    MVector() = default;
    MVector(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    MVector operator+(const MVector& o) const { return {x + o.x, y + o.y, z + o.z}; }
    MVector operator-(const MVector& o) const { return {x - o.x, y - o.y, z - o.z}; }
    MVector operator*(double s) const { return {x * s, y * s, z * s}; }
    MVector operator/(double s) const { return {x / s, y / s, z / s}; }
    double operator*(const MVector& o) const { return x * o.x + y * o.y + z * o.z; }
    MVector operator^(const MVector& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    double length() const { return std::sqrt(x * x + y * y + z * z); }
};
inline MVector operator*(double s, const MVector& v) { return v * s; }
