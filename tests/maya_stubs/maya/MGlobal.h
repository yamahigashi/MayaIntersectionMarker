#pragma once
#include "MString.h"
#include <cstdio>
class MGlobal {
public:
    static void displayInfo(const MString&) {}
    static void displayError(const MString& msg) { std::fprintf(stderr, "[MGlobal Error] %s\n", msg.asChar()); }
};
