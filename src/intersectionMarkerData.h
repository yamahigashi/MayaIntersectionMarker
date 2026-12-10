/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/
#pragma once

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

    // Flat batched draw arrays (1 drawManager.mesh call per primitive type)
    MPointArray triangles;
    MPointArray lines;
};
