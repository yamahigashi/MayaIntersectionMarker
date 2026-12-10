#pragma once
#include "rtcore.h"

#ifdef __cplusplus
extern "C" {
#endif

enum RTCGeometryType {
    RTC_GEOMETRY_TYPE_TRIANGLE = 0,
    RTC_GEOMETRY_TYPE_QUAD = 1,
    RTC_GEOMETRY_TYPE_USER = 8
};

struct RTCBoundsFunctionArguments {
    void* geometryUserPtr;
    unsigned int primID;
    unsigned int timeStep;
    struct RTCBounds* bounds_o;
};

typedef void (*RTCBoundsFunction)(const struct RTCBoundsFunctionArguments* args);

RTCGeometry rtcNewGeometry(RTCDevice device, enum RTCGeometryType type);
void rtcReleaseGeometry(RTCGeometry geometry);
void rtcSetGeometryBuildQuality(RTCGeometry geometry, enum RTCBuildQuality quality);
void rtcSetGeometryUserPrimitiveCount(RTCGeometry geometry, unsigned int userPrimitiveCount);
void rtcSetGeometryUserData(RTCGeometry geometry, void* ptr);
void rtcSetGeometryBoundsFunction(RTCGeometry geometry, RTCBoundsFunction bounds, void* userPtr);
void rtcCommitGeometry(RTCGeometry geometry);
enum RTCError rtcGetDeviceError(RTCDevice device);

#ifdef __cplusplus
}
#endif
