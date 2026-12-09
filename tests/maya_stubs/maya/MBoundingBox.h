#pragma once
#include "MPoint.h"
#include <algorithm>
#include <limits>
class MBoundingBox {
    MPoint minPt, maxPt;
    bool empty = true;
public:
    MBoundingBox()
        : minPt(std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()),
          maxPt(-std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(), -std::numeric_limits<double>::max()),
          empty(true) {}
    MBoundingBox(const MPoint& a, const MPoint& b) : empty(false) {
        minPt = MPoint(std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z));
        maxPt = MPoint(std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z));
    }
    void expand(const MPoint& p) {
        if (empty) { minPt = maxPt = p; empty = false; return; }
        minPt.x = std::min(minPt.x, p.x); minPt.y = std::min(minPt.y, p.y); minPt.z = std::min(minPt.z, p.z);
        maxPt.x = std::max(maxPt.x, p.x); maxPt.y = std::max(maxPt.y, p.y); maxPt.z = std::max(maxPt.z, p.z);
    }
    void expand(const MBoundingBox& b) {
        if (b.empty) return;
        expand(b.minPt);
        expand(b.maxPt);
    }
    MPoint min() const { return minPt; }
    MPoint max() const { return maxPt; }
    MPoint center() const { return (minPt + maxPt) / 2.0; }
    double width() const { return empty ? 0.0 : (maxPt.x - minPt.x); }
    double height() const { return empty ? 0.0 : (maxPt.y - minPt.y); }
    double depth() const { return empty ? 0.0 : (maxPt.z - minPt.z); }
    bool intersects(const MBoundingBox& o) const {
        if (empty || o.empty) return false;
        return (minPt.x <= o.maxPt.x && maxPt.x >= o.minPt.x) &&
               (minPt.y <= o.maxPt.y && maxPt.y >= o.minPt.y) &&
               (minPt.z <= o.maxPt.z && maxPt.z >= o.minPt.z);
    }
    bool contains(const MPoint& p) const {
        if (empty) return false;
        return p.x >= minPt.x && p.x <= maxPt.x &&
               p.y >= minPt.y && p.y <= maxPt.y &&
               p.z >= minPt.z && p.z <= maxPt.z;
    }
};
