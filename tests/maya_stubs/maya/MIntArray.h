#pragma once
#include <vector>
class MIntArray {
public:
    std::vector<int> data;
    unsigned int length() const { return (unsigned int)data.size(); }
    int operator[](unsigned int i) const { return data[i]; }
    int& operator[](unsigned int i) { return data[i]; }
    void append(int v) { data.push_back(v); }
};
