#pragma once
class MMatrix {
public:
    double matrix[4][4] = {
        {1,0,0,0},
        {0,1,0,0},
        {0,0,1,0},
        {0,0,0,1}
    };
    MMatrix() = default;
    const double* operator[](int r) const { return matrix[r]; }
    double* operator[](int r) { return matrix[r]; }
};
