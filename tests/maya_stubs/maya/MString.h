#pragma once
#include <string>
class MString {
public:
    std::string s;
    MString() = default;
    MString(const char* c) : s(c ? c : "") {}
    const char* asChar() const { return s.c_str(); }
};
