#pragma once
#include "MPoint.h"
#include <vector>
class MPointArray {
public:
    std::vector<MPoint> data;
    unsigned int length() const { return (unsigned int)data.size(); }
    const MPoint& operator[](unsigned int i) const { return data[i]; }
    MPoint& operator[](unsigned int i) { return data[i]; }
    void append(const MPoint& p) { data.push_back(p); }
    void clear() { data.clear(); }
};
