#include "EmbreeKernel.h"
#include "../utility.h"

#include <maya/MStatus.h>
#include <maya/MMatrix.h>
#include <maya/MFnMesh.h>
#include <maya/MBoundingBox.h>
#include <maya/MPoint.h>
#include <maya/MPointArray.h>
#include <maya/MIntArray.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

namespace {

double computeSurfaceArea(const MBoundingBox& box)
{
    const double w = box.width();
    const double h = box.height();
    const double d = box.depth();
    return 2.0 * (w * h + h * d + d * w);
}


struct SharedEmbreeDeviceState {
    std::mutex mutex;
    std::weak_ptr<void> weakDevice;
    std::atomic<int> lastErrorCode{ static_cast<int>(RTC_ERROR_NONE) };
};

SharedEmbreeDeviceState& getSharedDeviceState()
{
    static SharedEmbreeDeviceState state;
    return state;
}

const char* embreeErrorName(enum RTCError code)
{
    switch (code) {
        case RTC_ERROR_NONE: return "RTC_ERROR_NONE";
        case RTC_ERROR_UNKNOWN: return "RTC_ERROR_UNKNOWN";
        case RTC_ERROR_INVALID_ARGUMENT: return "RTC_ERROR_INVALID_ARGUMENT";
        case RTC_ERROR_INVALID_OPERATION: return "RTC_ERROR_INVALID_OPERATION";
        case RTC_ERROR_OUT_OF_MEMORY: return "RTC_ERROR_OUT_OF_MEMORY";
        case RTC_ERROR_UNSUPPORTED_CPU: return "RTC_ERROR_UNSUPPORTED_CPU";
        case RTC_ERROR_CANCELLED: return "RTC_ERROR_CANCELLED";
        default: return "RTC_ERROR_UNHANDLED";
    }
}

void errorHandler(void* userPtr, enum RTCError code, const char* str)
{
    if (userPtr) {
        auto* state = static_cast<SharedEmbreeDeviceState*>(userPtr);
        state->lastErrorCode.store(static_cast<int>(code), std::memory_order_relaxed);
    }
    std::fprintf(stderr, "Embree Error (%s): %s\n", embreeErrorName(code), str ? str : "");
}

std::shared_ptr<void> acquireSharedDevice()
{
    auto& state = getSharedDeviceState();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (auto existing = state.weakDevice.lock()) {
        return existing;
    }

    RTCDevice dev = rtcNewDevice(nullptr);
    if (!dev) {
        std::fprintf(stderr, "Embree Error: failed to create shared RTCDevice\n");
        return nullptr;
    }
    rtcSetDeviceErrorFunction(dev, errorHandler, &state);

    std::shared_ptr<void> owner(dev, [](void* ptr) {
        if (ptr) {
            rtcReleaseDevice(static_cast<RTCDevice>(ptr));
        }
    });
    state.weakDevice = owner;
    return owner;
}

inline uint64_t hashStep64(uint64_t h, uint64_t v)
{
    h ^= v + 0x9e3779b97f4a7c15ULL;
    h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9ULL;
    return h;
}

inline uint64_t hashFinalize64(uint64_t h)
{
    h ^= h >> 27;
    h *= 0x94d049bb133111ebULL;
    h ^= h >> 31;
    return h;
}

inline uint64_t computeTopologyHash(
    int numVerts,
    int numPolys,
    int numFaceVerts,
    const MIntArray& triangleCounts,
    const MIntArray& triangleVertices
)
{
    uint64_t h = 0x243f6a8885a308d3ULL;
    h = hashStep64(h, (static_cast<uint64_t>(static_cast<uint32_t>(numVerts)) << 32) |
                       static_cast<uint64_t>(static_cast<uint32_t>(numPolys)));
    h = hashStep64(h, (static_cast<uint64_t>(static_cast<uint32_t>(numFaceVerts)) << 32) |
                       static_cast<uint64_t>(triangleCounts.length()));
    h = hashStep64(h, static_cast<uint64_t>(triangleVertices.length()));

    const unsigned int countLen = triangleCounts.length();
    unsigned int i = 0;
    for (; i + 1 < countLen; i += 2) {
        const uint64_t packed =
            (static_cast<uint64_t>(static_cast<uint32_t>(triangleCounts[i])) << 32) |
             static_cast<uint64_t>(static_cast<uint32_t>(triangleCounts[i + 1]));
        h = hashStep64(h, packed);
    }
    if (i < countLen) {
        h = hashStep64(h, static_cast<uint64_t>(static_cast<uint32_t>(triangleCounts[i])));
    }

    const unsigned int vertLen = triangleVertices.length();
    i = 0;
    for (; i + 1 < vertLen; i += 2) {
        const uint64_t packed =
            (static_cast<uint64_t>(static_cast<uint32_t>(triangleVertices[i])) << 32) |
             static_cast<uint64_t>(static_cast<uint32_t>(triangleVertices[i + 1]));
        h = hashStep64(h, packed);
    }
    if (i < vertLen) {
        h = hashStep64(h, static_cast<uint64_t>(static_cast<uint32_t>(triangleVertices[i])));
    }

    return hashFinalize64(h);
}

inline float roundDownToFloat(double v)
{
    float f = static_cast<float>(v);
    if (static_cast<double>(f) > v) {
        f = std::nextafter(f, -(std::numeric_limits<float>::infinity)());
    }
    return f;
}

inline float roundUpToFloat(double v)
{
    float f = static_cast<float>(v);
    if (static_cast<double>(f) < v) {
        f = std::nextafter(f, (std::numeric_limits<float>::infinity)());
    }
    return f;
}

struct alignas(64) LineShard {
    std::mutex mutex;
    std::vector<glm::dvec3> points;
};

struct LineCollector {
    std::array<LineShard, 64> shards;

    LineShard& workerShard()
    {
        static std::atomic<uint32_t> nextSlot{0};
        thread_local const uint32_t slot = nextSlot.fetch_add(1, std::memory_order_relaxed);
        return shards[slot % shards.size()];
    }

    bool merge(std::vector<glm::dvec3>& output) const
    {
        try {
            size_t count = 0;
            for (const auto& shard : shards) count += shard.points.size();
            output.reserve(count);
            for (const auto& shard : shards)
                output.insert(output.end(), shard.points.begin(), shard.points.end());
        } catch (...) {
            output.clear();
            return false;
        }
        return true;
    }
};

struct CollideContext {
    const EmbreeKernel* kernelA;
    const EmbreeKernel* kernelB;
    std::atomic<uint8_t>* hitA;
    std::atomic<uint8_t>* hitB;
    LineCollector* lines;
    std::atomic<bool> failed{false};
};

} // namespace

EmbreeKernel::~EmbreeKernel()
{
    releaseScene();
    deviceOwner_.reset();
}

void EmbreeKernel::releaseScene()
{
    if (geom_) {
        rtcReleaseGeometry(geom_);
        geom_ = nullptr;
    }
    if (scene_) {
        rtcReleaseScene(scene_);
        scene_ = nullptr;
    }
    geomID_ = RTC_INVALID_GEOMETRY_ID;
}

void EmbreeKernel::boundsFunc(const struct RTCBoundsFunctionArguments* args)
{
    const EmbreeKernel* self = static_cast<const EmbreeKernel*>(args->geometryUserPtr);
    const size_t base = static_cast<size_t>(args->primID) * 3;
    const glm::dvec3& v0 = self->worldVertices_[self->triIndices_[base + 0]];
    const glm::dvec3& v1 = self->worldVertices_[self->triIndices_[base + 1]];
    const glm::dvec3& v2 = self->worldVertices_[self->triIndices_[base + 2]];

    const double minX = (std::min)({ v0.x, v1.x, v2.x });
    const double minY = (std::min)({ v0.y, v1.y, v2.y });
    const double minZ = (std::min)({ v0.z, v1.z, v2.z });
    const double maxX = (std::max)({ v0.x, v1.x, v2.x });
    const double maxY = (std::max)({ v0.y, v1.y, v2.y });
    const double maxZ = (std::max)({ v0.z, v1.z, v2.z });

    RTCBounds* b = args->bounds_o;
    b->lower_x = roundDownToFloat(minX);
    b->lower_y = roundDownToFloat(minY);
    b->lower_z = roundDownToFloat(minZ);
    b->upper_x = roundUpToFloat(maxX);
    b->upper_y = roundUpToFloat(maxY);
    b->upper_z = roundUpToFloat(maxZ);
}

template<bool CollectLines, bool Self>
void EmbreeKernel::collideCallback(void* userPtr, struct RTCCollision* collisions, unsigned int num_collisions)
{
    CollideContext* ctx = static_cast<CollideContext*>(userPtr);
    const EmbreeKernel* kA = ctx->kernelA;
    const EmbreeKernel* kB = ctx->kernelB;
    std::atomic<uint8_t>* hitA = ctx->hitA;
    std::atomic<uint8_t>* hitB = ctx->hitB;

    LineShard* shard = nullptr;
    std::unique_lock<std::mutex> shardLock;
    for (unsigned int i = 0; i < num_collisions; ++i) {
        const unsigned int pA = collisions[i].primID0;
        const unsigned int pB = collisions[i].primID1;
        if constexpr (Self) {
            if (pA >= pB) continue;
        }
        const int faceA = kA->triToFaceId_[pA];
        const int faceB = kB->triToFaceId_[pB];

        const size_t baseA = static_cast<size_t>(pA) * 3;
        const size_t baseB = static_cast<size_t>(pB) * 3;
        if constexpr (Self) {
            if (faceA == faceB) continue;
            const auto* a = kA->triIndices_.data() + baseA;
            const auto* b = kB->triIndices_.data() + baseB;
            if (a[0] == b[0] || a[0] == b[1] || a[0] == b[2] ||
                a[1] == b[0] || a[1] == b[1] || a[1] == b[2] ||
                a[2] == b[0] || a[2] == b[1] || a[2] == b[2]) continue;
        }
        if (!CollectLines && hitA[faceA].load(std::memory_order_relaxed) &&
            hitB[faceB].load(std::memory_order_relaxed)) {
            continue;
        }

        const glm::dvec3& a0 = kA->worldVertices_[kA->triIndices_[baseA + 0]];
        const glm::dvec3& a1 = kA->worldVertices_[kA->triIndices_[baseA + 1]];
        const glm::dvec3& a2 = kA->worldVertices_[kA->triIndices_[baseA + 2]];
        const glm::dvec3& b0 = kB->worldVertices_[kB->triIndices_[baseB + 0]];
        const glm::dvec3& b1 = kB->worldVertices_[kB->triIndices_[baseB + 1]];
        const glm::dvec3& b2 = kB->worldVertices_[kB->triIndices_[baseB + 2]];

        bool hit;
        if constexpr (CollectLines) {
            glm::dvec3 start, end;
            bool hasSegment;
            hit = intersectTriangleTriangleSegment(a0, a1, a2, b0, b1, b2, start, end, hasSegment);
            if (hasSegment) {
                try {
                    if (!shard) {
                        shard = &ctx->lines->workerShard();
                        shardLock = std::unique_lock<std::mutex>(shard->mutex);
                    }
                    shard->points.insert(shard->points.end(), {start, end});
                } catch (...) {
                    // Allocation errors must not unwind through rtcCollide.
                    ctx->failed.store(true, std::memory_order_relaxed);
                    return;
                }
            }
        } else {
            hit = intersectTriangleTriangle(a0, a1, a2, b0, b1, b2);
        }
        if (hit) {
            hitA[faceA].store(1, std::memory_order_relaxed);
            hitB[faceB].store(1, std::memory_order_relaxed);
        }
    }
}

MStatus EmbreeKernel::update(const MObject& meshObject, const MMatrix& offsetMatrix, uint64_t stateHash)
{
    MStatus status;
    MFnMesh meshFn(meshObject, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return update(meshFn, offsetMatrix, stateHash);
}

MStatus EmbreeKernel::update(const MFnMesh& meshFn, const MMatrix& offsetMatrix, uint64_t stateHash)
{
    MStatus status;

    const int curNumVerts = meshFn.numVertices(&status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const int curNumPolys = meshFn.numPolygons();
    const int curNumFaceVerts = meshFn.numFaceVertices();

    if (!deviceOwner_) {
        deviceOwner_ = acquireSharedDevice();
        if (!deviceOwner_) {
            return MStatus::kFailure;
        }
    }
    RTCDevice dev = device();

    if (curNumPolys <= 0 || curNumVerts <= 0) {
        MIntArray emptyCounts;
        MIntArray emptyVerts;
        releaseScene();
        triIndices_.clear();
        triToFaceId_.clear();
        worldVertices_.clear();
        worldBounds_ = MBoundingBox();
        numVertices_ = curNumVerts;
        numPolygons_ = curNumPolys;
        numFaceVertices_ = curNumFaceVerts;
        topologyHash_ = computeTopologyHash(curNumVerts, curNumPolys, curNumFaceVerts, emptyCounts, emptyVerts);
        lastStateHash_ = stateHash ? stateHash : getVertexChecksum64(meshFn, offsetMatrix);
        return MStatus::kSuccess;
    }

    // Read raw polygon connectivity via getVertices() (does NOT trigger Maya triangulation)
    MIntArray polyCounts;
    MIntArray polyConnects;
    status = meshFn.getVertices(polyCounts, polyConnects);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    const uint64_t curTopologyHash = computeTopologyHash(
        curNumVerts, curNumPolys, curNumFaceVerts, polyCounts, polyConnects);

    const bool topologyChanged =
        (scene_ == nullptr) ||
        (curNumVerts != numVertices_) ||
        (curNumPolys != numPolygons_) ||
        (curNumFaceVerts != numFaceVertices_) ||
        (curTopologyHash != topologyHash_);

    if (!topologyChanged && stateHash != 0 && stateHash == lastStateHash_) {
        return MStatus::kSuccess;
    }

    if (topologyChanged) {
        MIntArray triangleCounts;
        MIntArray triangleVertices;
        status = meshFn.getTriangles(triangleCounts, triangleVertices);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        const size_t totalTris = static_cast<size_t>(triangleVertices.length()) / 3;

        releaseScene();
        triIndices_.clear();
        triToFaceId_.clear();
        lastStateHash_ = 0;

        numVertices_ = curNumVerts;
        numPolygons_ = curNumPolys;
        numFaceVertices_ = curNumFaceVerts;
        topologyHash_ = curTopologyHash;

        triToFaceId_.reserve(totalTris);
        const unsigned int countLen = triangleCounts.length();
        const int polyLimit = (std::min)(curNumPolys, static_cast<int>(countLen));
        for (int polyIdx = 0; polyIdx < polyLimit; ++polyIdx) {
            const int count = triangleCounts[static_cast<unsigned int>(polyIdx)];
            for (int t = 0; t < count; ++t) {
                triToFaceId_.push_back(polyIdx);
            }
        }

        const size_t safeTris = (std::min)(totalTris, triToFaceId_.size());
        triToFaceId_.resize(safeTris);
        triIndices_.resize(safeTris * 3);
        for (size_t i = 0; i < safeTris * 3; ++i) {
            const int vIdx = triangleVertices[static_cast<unsigned int>(i)];
            if (vIdx < 0 || vIdx >= curNumVerts) {
                triIndices_.clear();
                triToFaceId_.clear();
                worldBounds_ = MBoundingBox();
                return MStatus::kFailure;
            }
            triIndices_[i] = static_cast<uint32_t>(vIdx);
        }

        scene_ = rtcNewScene(dev);
        if (!scene_) {
            std::fprintf(stderr, "Embree Error: failed to create RTCScene\n");
            return MStatus::kFailure;
        }
        rtcSetSceneFlags(scene_, RTC_SCENE_FLAG_DYNAMIC);
        rtcSetSceneBuildQuality(scene_, RTC_BUILD_QUALITY_LOW);

        if (!triToFaceId_.empty()) {
            geom_ = rtcNewGeometry(dev, RTC_GEOMETRY_TYPE_USER);
            if (!geom_) {
                std::fprintf(stderr, "Embree Error: failed to create RTCGeometry\n");
                releaseScene();
                return MStatus::kFailure;
            }
            rtcSetGeometryBuildQuality(geom_, RTC_BUILD_QUALITY_REFIT);
            rtcSetGeometryUserPrimitiveCount(geom_, static_cast<unsigned int>(triToFaceId_.size()));
            rtcSetGeometryUserData(geom_, this);
            rtcSetGeometryBoundsFunction(geom_, EmbreeKernel::boundsFunc, this);
            geomID_ = rtcAttachGeometry(scene_, geom_);
            if (geomID_ == RTC_INVALID_GEOMETRY_ID || rtcGetDeviceError(dev) != RTC_ERROR_NONE) {
                releaseScene();
                return MStatus::kFailure;
            }
        }
    }

    // Update contiguous world-space vertex positions and world AABB in a single pass
    worldVertices_.resize(static_cast<size_t>(curNumVerts));
    double minX = (std::numeric_limits<double>::max)();
    double minY = (std::numeric_limits<double>::max)();
    double minZ = (std::numeric_limits<double>::max)();
    double maxX = -(std::numeric_limits<double>::max)();
    double maxY = -(std::numeric_limits<double>::max)();
    double maxZ = -(std::numeric_limits<double>::max)();

    const double m00 = offsetMatrix[0][0], m01 = offsetMatrix[0][1], m02 = offsetMatrix[0][2];
    const double m10 = offsetMatrix[1][0], m11 = offsetMatrix[1][1], m12 = offsetMatrix[1][2];
    const double m20 = offsetMatrix[2][0], m21 = offsetMatrix[2][1], m22 = offsetMatrix[2][2];
    const double m30 = offsetMatrix[3][0], m31 = offsetMatrix[3][1], m32 = offsetMatrix[3][2];

    VertexChecksum64 checksum(curNumVerts, curNumPolys, curNumFaceVerts);
    auto storeVertex = [&](size_t i, auto x, auto y, auto z) {
        if (stateHash == 0) {
            checksum.add(x);
            checksum.add(y);
            checksum.add(z);
        }
        const double wx = x * m00 + y * m10 + z * m20 + m30;
        const double wy = x * m01 + y * m11 + z * m21 + m31;
        const double wz = x * m02 + y * m12 + z * m22 + m32;
        worldVertices_[static_cast<size_t>(i)] = glm::dvec3(wx, wy, wz);
        minX = (std::min)(minX, wx);
        minY = (std::min)(minY, wy);
        minZ = (std::min)(minZ, wz);
        maxX = (std::max)(maxX, wx);
        maxY = (std::max)(maxY, wy);
        maxZ = (std::max)(maxZ, wz);
    };

    const float* rawPts = meshFn.getRawPoints(&status);
    if (status && rawPts) {
        for (size_t i = 0; i < static_cast<size_t>(curNumVerts); ++i) {
            storeVertex(i, rawPts[3 * i], rawPts[3 * i + 1], rawPts[3 * i + 2]);
        }
    } else {
        MPointArray pts;
        status = meshFn.getPoints(pts, MSpace::kObject);
        if (!status || pts.length() != static_cast<unsigned int>(curNumVerts)) {
            releaseScene();
            return MStatus::kFailure;
        }
        for (unsigned int i = 0; i < pts.length(); ++i) {
            const MPoint& p = pts[i];
            storeVertex(i, p.x, p.y, p.z);
        }
    }
    worldBounds_ = MBoundingBox(MPoint(minX, minY, minZ), MPoint(maxX, maxY, maxZ));

    const uint64_t computedStateHash = stateHash ? stateHash : checksum.finish(offsetMatrix);
    if (!topologyChanged && computedStateHash == lastStateHash_) return MStatus::kSuccess;

    if (geom_ && scene_) {
        const double curArea = computeSurfaceArea(worldBounds_);
        const bool degraded = !topologyChanged && (buildSurfaceArea_ > 1e-12
            ? curArea > buildSurfaceArea_ * 4.0 || curArea < buildSurfaceArea_ * 0.25
            : curArea > 1e-6);
        if (degraded) {
            rtcSetGeometryBuildQuality(geom_, RTC_BUILD_QUALITY_LOW);
        }
        rtcCommitGeometry(geom_);
        if (rtcGetDeviceError(dev) != RTC_ERROR_NONE) {
            releaseScene();
            return MStatus::kFailure;
        }
        rtcCommitScene(scene_);
        if (rtcGetDeviceError(dev) != RTC_ERROR_NONE) {
            releaseScene();
            return MStatus::kFailure;
        }
        ++commitCount_;
        if (degraded) {
            rtcSetGeometryBuildQuality(geom_, RTC_BUILD_QUALITY_REFIT);
        }
        if (topologyChanged || degraded) {
            buildSurfaceArea_ = curArea;
            ++rebuildCount_;
        }
    }

    lastStateHash_ = computedStateHash;
    return MStatus::kSuccess;
}

MStatus EmbreeKernel::build(const MObject& meshObject, const MBoundingBox& /*bbox*/, const MMatrix& offsetMatrix)
{
    return update(meshObject, offsetMatrix);
}

void EmbreeKernel::selfCollideCallback(void* userPtr, RTCCollision* collisions, unsigned int count)
{
    if (static_cast<CollideContext*>(userPtr)->lines) {
        collideCallback<true, true>(userPtr, collisions, count);
    } else {
        collideCallback<false, true>(userPtr, collisions, count);
    }
}

bool EmbreeKernel::collideSelf(std::vector<int>& outFaces, std::vector<glm::dvec3>* outLinePoints) const
{
    outFaces.clear();
    if (outLinePoints) outLinePoints->clear();
    if (!scene_ || !geom_ || triToFaceId_.empty()) return true;

    RTCDevice dev = device();
    if (!dev) return false;
    auto hit = std::make_unique<std::atomic<uint8_t>[]>(numPolygons_);
    for (int face = 0; face < numPolygons_; ++face) {
        hit[face].store(0, std::memory_order_relaxed);
    }

    std::optional<LineCollector> collector;
    if (outLinePoints) collector.emplace();
    CollideContext ctx{this, this, hit.get(), hit.get(), collector ? &*collector : nullptr};
    rtcCollide(scene_, scene_, selfCollideCallback, &ctx);
    if (rtcGetDeviceError(dev) != RTC_ERROR_NONE || ctx.failed.load(std::memory_order_relaxed)) {
        if (outLinePoints) outLinePoints->clear();
        return false;
    }
    if (collector && !collector->merge(*outLinePoints)) return false;
    for (int face = 0; face < numPolygons_; ++face) {
        if (hit[face].load(std::memory_order_relaxed)) outFaces.push_back(face);
    }
    return true;
}

bool EmbreeKernel::collide(
    const EmbreeKernel& other,
    std::vector<int>& outFacesA,
    std::vector<int>& outFacesB,
    std::vector<glm::dvec3>* outLinePoints
) const
{
    if (outLinePoints) outLinePoints->clear();
    outFacesA.clear();
    outFacesB.clear();

    if (!scene_ || !other.scene_ || triToFaceId_.empty() || other.triToFaceId_.empty()) {
        return true;
    }

    if (!intersectBoxBox(worldBounds_, other.worldBounds_)) {
        return true;
    }

    RTCDevice dev = device();
    if (!dev || dev != other.device()) {
        return false;
    }

    std::unique_ptr<std::atomic<uint8_t>[]> hitA(new std::atomic<uint8_t>[static_cast<size_t>(numPolygons_)]);
    std::unique_ptr<std::atomic<uint8_t>[]> hitB(new std::atomic<uint8_t>[static_cast<size_t>(other.numPolygons_)]);
    for (int i = 0; i < numPolygons_; ++i) {
        hitA[static_cast<size_t>(i)].store(0, std::memory_order_relaxed);
    }
    for (int i = 0; i < other.numPolygons_; ++i) {
        hitB[static_cast<size_t>(i)].store(0, std::memory_order_relaxed);
    }

    std::optional<LineCollector> collector;
    if (outLinePoints) collector.emplace();
    CollideContext ctx{ this, &other, hitA.get(), hitB.get(), collector ? &*collector : nullptr };
    rtcCollide(scene_, other.scene_, outLinePoints ? collideCallback<true> : collideCallback<false>, &ctx);

    if (rtcGetDeviceError(dev) != RTC_ERROR_NONE || ctx.failed.load(std::memory_order_relaxed)) {
        if (outLinePoints) outLinePoints->clear();
        outFacesA.clear();
        outFacesB.clear();
        return false;
    }

    if (collector && !collector->merge(*outLinePoints)) return false;
    for (int i = 0; i < numPolygons_; ++i) {
        if (hitA[static_cast<size_t>(i)].load(std::memory_order_relaxed)) {
            outFacesA.push_back(i);
        }
    }
    for (int i = 0; i < other.numPolygons_; ++i) {
        if (hitB[static_cast<size_t>(i)].load(std::memory_order_relaxed)) {
            outFacesB.push_back(i);
        }
    }
    return true;
}

bool EmbreeKernel::collide(
    const EmbreeKernel& other,
    std::unordered_set<int>& outFacesA,
    std::unordered_set<int>& outFacesB
) const
{
    outFacesA.clear();
    outFacesB.clear();
    std::vector<int> vecA;
    std::vector<int> vecB;
    if (!collide(other, vecA, vecB)) {
        return false;
    }
    outFacesA.insert(vecA.begin(), vecA.end());
    outFacesB.insert(vecB.begin(), vecB.end());
    return true;
}

std::vector<TriangleData> EmbreeKernel::intersectKernelTriangle(const TriangleData& triangleB) const
{
    std::vector<TriangleData> intersectingA;
    const size_t numTris = triToFaceId_.size();
    if (numTris == 0) {
        return intersectingA;
    }

    const glm::dvec3 b0(triangleB.vertices[0].x, triangleB.vertices[0].y, triangleB.vertices[0].z);
    const glm::dvec3 b1(triangleB.vertices[1].x, triangleB.vertices[1].y, triangleB.vertices[1].z);
    const glm::dvec3 b2(triangleB.vertices[2].x, triangleB.vertices[2].y, triangleB.vertices[2].z);

    const double bMinX = triangleB.bbox.min().x;
    const double bMinY = triangleB.bbox.min().y;
    const double bMinZ = triangleB.bbox.min().z;
    const double bMaxX = triangleB.bbox.max().x;
    const double bMaxY = triangleB.bbox.max().y;
    const double bMaxZ = triangleB.bbox.max().z;

    for (size_t i = 0; i < numTris; ++i) {
        const size_t base = i * 3;
        const glm::dvec3& a0 = worldVertices_[triIndices_[base + 0]];
        const glm::dvec3& a1 = worldVertices_[triIndices_[base + 1]];
        const glm::dvec3& a2 = worldVertices_[triIndices_[base + 2]];

        const double aMinX = (std::min)({ a0.x, a1.x, a2.x });
        const double aMaxX = (std::max)({ a0.x, a1.x, a2.x });
        if (aMaxX < bMinX || aMinX > bMaxX) continue;

        const double aMinY = (std::min)({ a0.y, a1.y, a2.y });
        const double aMaxY = (std::max)({ a0.y, a1.y, a2.y });
        if (aMaxY < bMinY || aMinY > bMaxY) continue;

        const double aMinZ = (std::min)({ a0.z, a1.z, a2.z });
        const double aMaxZ = (std::max)({ a0.z, a1.z, a2.z });
        if (aMaxZ < bMinZ || aMinZ > bMaxZ) continue;

        if (intersectTriangleTriangle(a0, a1, a2, b0, b1, b2)) {
            intersectingA.emplace_back(
                triToFaceId_[i],
                static_cast<int>(i),
                MPoint(a0.x, a0.y, a0.z),
                MPoint(a1.x, a1.y, a1.z),
                MPoint(a2.x, a2.y, a2.z)
            );
        }
    }

    return intersectingA;
}

K2KIntersection EmbreeKernel::intersectKernelKernel(SpatialDivisionKernel& otherKernel) const
{
    std::vector<TriangleData> intersectedTrianglesA;
    std::vector<TriangleData> intersectedTrianglesB;

    EmbreeKernel* other = dynamic_cast<EmbreeKernel*>(&otherKernel);
    if (!other || !scene_ || !other->scene_) {
        return std::make_pair(intersectedTrianglesA, intersectedTrianglesB);
    }

    std::unordered_set<int> facesA;
    std::unordered_set<int> facesB;
    collide(*other, facesA, facesB);

    intersectedTrianglesA.reserve(facesA.size());
    for (int faceId : facesA) {
        TriangleData td;
        td.faceIndex = faceId;
        td.triangleIndex = 0;
        intersectedTrianglesA.push_back(td);
    }
    intersectedTrianglesB.reserve(facesB.size());
    for (int faceId : facesB) {
        TriangleData td;
        td.faceIndex = faceId;
        td.triangleIndex = 0;
        intersectedTrianglesB.push_back(td);
    }

    return std::make_pair(intersectedTrianglesA, intersectedTrianglesB);
}
