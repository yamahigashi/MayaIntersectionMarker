#include <embree4/rtcore.h>
#include <embree4/rtcore_geometry.h>
#include <embree4/rtcore_scene.h>

#include <algorithm>
#include <vector>

struct RTCDeviceTy {
    RTCError lastError = RTC_ERROR_NONE;
    RTCErrorFunction errorFn = nullptr;
    void* errorUserPtr = nullptr;
};

struct RTCGeometryTy {
    RTCDeviceTy* device = nullptr;
    RTCGeometryType type = RTC_GEOMETRY_TYPE_USER;
    RTCBuildQuality quality = RTC_BUILD_QUALITY_LOW;
    unsigned int primCount = 0;
    void* userData = nullptr;
    RTCBoundsFunction boundsFn = nullptr;
    void* boundsUserPtr = nullptr;
    std::vector<RTCBounds> cachedBounds;
    int commitCount = 0;
};

struct RTCSceneTy {
    RTCDeviceTy* device = nullptr;
    RTCSceneFlags flags = RTC_SCENE_FLAG_NONE;
    RTCBuildQuality quality = RTC_BUILD_QUALITY_LOW;
    std::vector<RTCGeometryTy*> geoms;
    int commitCount = 0;
};

static inline void reportMockError(RTCDeviceTy* device, RTCError code, const char* msg) {
    if (!device) return;
    device->lastError = code;
    if (device->errorFn) {
        device->errorFn(device->errorUserPtr, code, msg);
    }
}

extern "C" {

RTCDevice rtcNewDevice(const char*) {
    return new RTCDeviceTy();
}

void rtcReleaseDevice(RTCDevice device) {
    delete device;
}

void rtcSetDeviceErrorFunction(RTCDevice device, RTCErrorFunction error, void* userPtr) {
    if (!device) return;
    device->errorFn = error;
    device->errorUserPtr = userPtr;
}

enum RTCError rtcGetDeviceError(RTCDevice device) {
    if (!device) return RTC_ERROR_INVALID_ARGUMENT;
    enum RTCError err = device->lastError;
    device->lastError = RTC_ERROR_NONE;
    return err;
}

RTCScene rtcNewScene(RTCDevice device) {
    if (!device) return nullptr;
    auto* s = new RTCSceneTy();
    s->device = device;
    return s;
}

void rtcReleaseScene(RTCScene scene) {
    delete scene;
}

void rtcSetSceneFlags(RTCScene scene, enum RTCSceneFlags flags) {
    if (scene) scene->flags = flags;
}

void rtcSetSceneBuildQuality(RTCScene scene, enum RTCBuildQuality quality) {
    if (scene) scene->quality = quality;
}

RTCGeometry rtcNewGeometry(RTCDevice device, enum RTCGeometryType type) {
    if (!device) return nullptr;
    auto* g = new RTCGeometryTy();
    g->device = device;
    g->type = type;
    return g;
}

void rtcReleaseGeometry(RTCGeometry geometry) {
    delete geometry;
}

void rtcSetGeometryBuildQuality(RTCGeometry geometry, enum RTCBuildQuality quality) {
    if (geometry) geometry->quality = quality;
}

void rtcSetGeometryUserPrimitiveCount(RTCGeometry geometry, unsigned int count) {
    if (geometry) geometry->primCount = count;
}

void rtcSetGeometryUserData(RTCGeometry geometry, void* ptr) {
    if (geometry) geometry->userData = ptr;
}

void rtcSetGeometryBoundsFunction(RTCGeometry geometry, RTCBoundsFunction bounds, void* userPtr) {
    if (geometry) {
        geometry->boundsFn = bounds;
        geometry->boundsUserPtr = userPtr;
    }
}

unsigned int rtcAttachGeometry(RTCScene scene, RTCGeometry geometry) {
    if (!scene || !geometry) return RTC_INVALID_GEOMETRY_ID;
    if (scene->device != geometry->device) {
        reportMockError(scene->device, RTC_ERROR_INVALID_OPERATION, "rtcAttachGeometry: device mismatch");
        return RTC_INVALID_GEOMETRY_ID;
    }
    unsigned int id = static_cast<unsigned int>(scene->geoms.size());
    scene->geoms.push_back(geometry);
    return id;
}

void rtcCommitGeometry(RTCGeometry geometry) {
    if (!geometry) return;
    geometry->commitCount++;
    geometry->cachedBounds.resize(geometry->primCount);
    if (geometry->boundsFn) {
        for (unsigned int i = 0; i < geometry->primCount; ++i) {
            RTCBoundsFunctionArguments args{};
            args.geometryUserPtr = geometry->boundsUserPtr ? geometry->boundsUserPtr : geometry->userData;
            args.primID = i;
            args.timeStep = 0;
            args.bounds_o = &geometry->cachedBounds[i];
            geometry->boundsFn(&args);
        }
    }
}

void rtcCommitScene(RTCScene scene) {
    if (!scene) return;
    scene->commitCount++;
}

static inline bool boundsOverlap(const RTCBounds& a, const RTCBounds& b) {
    return (a.lower_x <= b.upper_x && a.upper_x >= b.lower_x) &&
           (a.lower_y <= b.upper_y && a.upper_y >= b.lower_y) &&
           (a.lower_z <= b.upper_z && a.upper_z >= b.lower_z);
}

void rtcCollide(RTCScene scene0, RTCScene scene1, RTCCollideFunc callback, void* userPtr) {
    if (!scene0 || !scene1 || !callback) return;
    if (scene0->device != scene1->device) {
        reportMockError(scene0->device, RTC_ERROR_INVALID_OPERATION, "rtcCollide: scenes belong to different RTCDevices");
        return;
    }

    std::vector<RTCCollision> batch;
    batch.reserve(64);

    for (unsigned int g0 = 0; g0 < scene0->geoms.size(); ++g0) {
        const auto* geom0 = scene0->geoms[g0];
        if (!geom0) continue;
        for (unsigned int g1 = 0; g1 < scene1->geoms.size(); ++g1) {
            const auto* geom1 = scene1->geoms[g1];
            if (!geom1) continue;

            for (unsigned int p0 = 0; p0 < geom0->primCount; ++p0) {
                const RTCBounds& b0 = geom0->cachedBounds[p0];
                for (unsigned int p1 = 0; p1 < geom1->primCount; ++p1) {
                    if (boundsOverlap(b0, geom1->cachedBounds[p1])) {
                        batch.push_back({g0, p0, g1, p1});
                        if (batch.size() >= 64) {
                            callback(userPtr, batch.data(), static_cast<unsigned int>(batch.size()));
                            batch.clear();
                        }
                    }
                }
            }
        }
    }

    if (!batch.empty()) {
        callback(userPtr, batch.data(), static_cast<unsigned int>(batch.size()));
    }
}

} // extern "C"
