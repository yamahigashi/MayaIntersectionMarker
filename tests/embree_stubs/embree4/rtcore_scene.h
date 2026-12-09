#pragma once
#include "rtcore.h"
#include "rtcore_geometry.h"

#ifdef __cplusplus
extern "C" {
#endif

enum RTCSceneFlags {
    RTC_SCENE_FLAG_NONE = 0,
    RTC_SCENE_FLAG_DYNAMIC = (1 << 0),
    RTC_SCENE_FLAG_COMPACT = (1 << 1),
    RTC_SCENE_FLAG_ROBUST = (1 << 2)
};

struct RTCCollision {
    unsigned int geomID0;
    unsigned int primID0;
    unsigned int geomID1;
    unsigned int primID1;
};

typedef void (*RTCCollideFunc)(void* userPtr, struct RTCCollision* collisions, unsigned int num_collisions);

RTCScene rtcNewScene(RTCDevice device);
void rtcReleaseScene(RTCScene scene);
void rtcSetSceneFlags(RTCScene scene, enum RTCSceneFlags flags);
void rtcSetSceneBuildQuality(RTCScene scene, enum RTCBuildQuality quality);
unsigned int rtcAttachGeometry(RTCScene scene, RTCGeometry geometry);
void rtcCommitScene(RTCScene scene);
void rtcCollide(RTCScene scene0, RTCScene scene1, RTCCollideFunc callback, void* userPtr);

#ifdef __cplusplus
}
#endif
