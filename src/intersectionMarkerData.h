/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/
#pragma once

#include <cstdint>

#include <maya/MColor.h>
#include <maya/MUserData.h>
#include <maya/MPointArray.h>

class IntersectionMarkerData : public MUserData
{
public:
#if MAYA_API_VERSION < 20220000
    IntersectionMarkerData() : MUserData(/* deleteAfterUse */ false) {}
#else
    IntersectionMarkerData() : MUserData() {}
#endif
    ~IntersectionMarkerData() override = default;

    MPointArray trianglesA;
    MPointArray trianglesB;
    MPointArray lines;
    MColor colorA{1.0f, 0.0f, 0.0f, 1.0f};
    MColor colorB{1.0f, 0.0f, 0.0f, 1.0f};
    MColor contourColor{1.0f, 0.95f, 0.1f, 1.0f};
    float contourLineWidth = 2.0f;
    bool xrayMode = false;
    bool showContourLines = true;
    bool hasPrevChecksum = false;
    uint64_t prevChecksumA = 0;
    uint64_t prevChecksumB = 0;
};
