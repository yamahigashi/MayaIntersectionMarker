#include "EmbreeKernel.h"
#include "../utility.h"

#include <maya/MStatus.h>
#include <maya/MMatrix.h>
#include <maya/MFnMesh.h>
#include <maya/MBoundingBox.h>
#include <maya/MPoint.h>
#include <maya/MPointArray.h>
#include <maya/MIntArray.h>
#include <maya/MGlobal.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

namespace {

void errorHandler(void* /*userPtr*/, enum RTCError code, const char* str)
{
    MGlobal::displayError("Embree Error: ");
    switch (code) {
        case RTC_ERROR_NONE:
            MGlobal::displayError("No error has been recorded.\n");
            break;
        case RTC_ERROR_UNKNOWN:
            MGlobal::displayError("An unknown error has occurred.\n");
            break;
        case RTC_ERROR_INVALID_ARGUMENT:
            MGlobal::displayError("An invalid argument was passed.\n");
            break;
        case RTC_ERROR_INVALID_OPERATION:
            MGlobal::displayError("The operation is not allowed for the current state.\n");
            break;
        case RTC_ERROR_OUT_OF_MEMORY:
            MGlobal::displayError("There is not enough memory left to complete the operation.\n");
            break;
        case RTC_ERROR_UNSUPPORTED_CPU:
            MGlobal::displayError("The CPU must support at least SSE2.\n");
            break;
        case RTC_ERROR_CANCELLED:
            MGlobal::displayError("The operation was cancelled by the user.\n");
            break;
        default:
            MGlobal::displayError("Unhandled Embree error code.\n");
            break;
    }
    if (str) {
        MGlobal::displayError(str);
    }
}

inline float roundDownToFloat(double v)
{
    float f = static_cast<float>(v);
    if (static_cast<double>(f) > v) {
        f = std::nextafter(f, -std::numeric_limits<float>::infinity());
    }
    return f;
}

inline float roundUpToFloat(double v)
{
    float f = static_cast<float>(v);
    if (static_cast<double>(f) < v) {
        f = std::nextafter(f, std::numeric_limits<float>::infinity());
    }
    return f;
}

struct CollideContext {
    const EmbreeKernel* kernelA;
    const EmbreeKernel* kernelB;
    std::atomic<uint8_t>* hitA;
    std::atomic<uint8_t>* hitB;
};

} // namespace

EmbreeKernel::~EmbreeKernel()
{
    releaseScene();
    if (device_) {
        rtcReleaseDevice(device_);
        device_ = nullptr;
    }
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

void EmbreeKernel::collideCallback(void* userPtr, struct RTCCollision* collisions, unsigned int num_collisions)
{
    CollideContext* ctx = static_cast<CollideContext*>(userPtr);
    const EmbreeKernel* kA = ctx->kernelA;
    const EmbreeKernel* kB = ctx->kernelB;
    std::atomic<uint8_t>* hitA = ctx->hitA;
    std::atomic<uint8_t>* hitB = ctx->hitB;

    for (unsigned int i = 0; i < num_collisions; ++i) {
        const unsigned int pA = collisions[i].primID0;
        const unsigned int pB = collisions[i].primID1;
        const int faceA = kA->triToFaceId_[pA];
        const int faceB = kB->triToFaceId_[pB];

        if (hitA[faceA].load(std::memory_order_relaxed) &&
            hitB[faceB].load(std::memory_order_relaxed)) {
            continue;
        }

        const size_t baseA = static_cast<size_t>(pA) * 3;
        const size_t baseB = static_cast<size_t>(pB) * 3;
        const glm::dvec3& a0 = kA->worldVertices_[kA->triIndices_[baseA + 0]];
        const glm::dvec3& a1 = kA->worldVertices_[kA->triIndices_[baseA + 1]];
        const glm::dvec3& a2 = kA->worldVertices_[kA->triIndices_[baseA + 2]];
        const glm::dvec3& b0 = kB->worldVertices_[kB->triIndices_[baseB + 0]];
        const glm::dvec3& b1 = kB->worldVertices_[kB->triIndices_[baseB + 1]];
        const glm::dvec3& b2 = kB->worldVertices_[kB->triIndices_[baseB + 2]];

        if (intersectTriangleTriangle(a0, a1, a2, b0, b1, b2)) {
            hitA[faceA].store(1, std::memory_order_relaxed);
            hitB[faceB].store(1, std::memory_order_relaxed);
        }
    }
}

MStatus EmbreeKernel::update(const MObject& meshObject, const MMatrix& offsetMatrix)
{
    MStatus status;
    MFnMesh meshFn(meshObject, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    const int curNumVerts = meshFn.numVertices(&status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const int curNumPolys = meshFn.numPolygons();
    const int curNumFaceVerts = meshFn.numFaceVertices();

    if (!device_) {
        device_ = rtcNewDevice(nullptr);
        if (!device_) {
            MGlobal::displayError("Failed to create Embree device");
            return MStatus::kFailure;
        }
        rtcSetDeviceErrorFunction(device_, errorHandler, nullptr);
    }

    const bool topologyChanged =
        (scene_ == nullptr) ||
        (curNumVerts != numVertices_) ||
        (curNumPolys != numPolygons_) ||
        (curNumFaceVerts != numFaceVertices_);

    if (topologyChanged) {
        releaseScene();
        triIndices_.clear();
        triToFaceId_.clear();

        numVertices_ = curNumVerts;
        numPolygons_ = curNumPolys;
        numFaceVertices_ = curNumFaceVerts;

        if (curNumPolys > 0 && curNumVerts > 0) {
            MIntArray triangleCounts;
            MIntArray triangleVertices;
            status = meshFn.getTriangles(triangleCounts, triangleVertices);
            CHECK_MSTATUS_AND_RETURN_IT(status);

            const size_t totalTris = static_cast<size_t>(triangleVertices.length()) / 3;
            triIndices_.resize(totalTris * 3);
            for (size_t i = 0; i < totalTris * 3; ++i) {
                triIndices_[i] = triangleVertices[static_cast<unsigned int>(i)];
            }

            triToFaceId_.reserve(totalTris);
            for (int polyIdx = 0; polyIdx < curNumPolys; ++polyIdx) {
                const int count = triangleCounts[static_cast<unsigned int>(polyIdx)];
                for (int t = 0; t < count; ++t) {
                    triToFaceId_.push_back(polyIdx);
                }
            }

            scene_ = rtcNewScene(device_);
            if (!scene_) {
                MGlobal::displayError("Failed to create Embree scene");
                return MStatus::kFailure;
            }
            rtcSetSceneFlags(scene_, RTC_SCENE_FLAG_DYNAMIC);
            rtcSetSceneBuildQuality(scene_, RTC_BUILD_QUALITY_LOW);

            if (!triToFaceId_.empty()) {
                geom_ = rtcNewGeometry(device_, RTC_GEOMETRY_TYPE_USER);
                if (!geom_) {
                    MGlobal::displayError("Failed to create Embree user geometry");
                    releaseScene();
                    return MStatus::kFailure;
                }
                rtcSetGeometryBuildQuality(geom_, RTC_BUILD_QUALITY_LOW);
                rtcSetGeometryUserPrimitiveCount(geom_, static_cast<unsigned int>(triToFaceId_.size()));
                rtcSetGeometryUserData(geom_, this);
                rtcSetGeometryBoundsFunction(geom_, EmbreeKernel::boundsFunc, this);
                geomID_ = rtcAttachGeometry(scene_, geom_);
            }
        }
    }

    // Update contiguous world-space vertex positions (both rebuild and refit frames)
    worldVertices_.resize(static_cast<size_t>(curNumVerts));
    if (curNumVerts > 0) {
        const double m00 = offsetMatrix[0][0], m01 = offsetMatrix[0][1], m02 = offsetMatrix[0][2];
        const double m10 = offsetMatrix[1][0], m11 = offsetMatrix[1][1], m12 = offsetMatrix[1][2];
        const double m20 = offsetMatrix[2][0], m21 = offsetMatrix[2][1], m22 = offsetMatrix[2][2];
        const double m30 = offsetMatrix[3][0], m31 = offsetMatrix[3][1], m32 = offsetMatrix[3][2];

        const float* rawPts = meshFn.getRawPoints(&status);
        if (status && rawPts) {
            for (int i = 0; i < curNumVerts; ++i) {
                const double x = static_cast<double>(rawPts[3 * i + 0]);
                const double y = static_cast<double>(rawPts[3 * i + 1]);
                const double z = static_cast<double>(rawPts[3 * i + 2]);
                worldVertices_[static_cast<size_t>(i)] = glm::dvec3(
                    x * m00 + y * m10 + z * m20 + m30,
                    x * m01 + y * m11 + z * m21 + m31,
                    x * m02 + y * m12 + z * m22 + m32
                );
            }
        } else {
            MPointArray pts;
            status = meshFn.getPoints(pts, MSpace::kObject);
            CHECK_MSTATUS_AND_RETURN_IT(status);
            for (int i = 0; i < curNumVerts; ++i) {
                const MPoint& p = pts[static_cast<unsigned int>(i)];
                worldVertices_[static_cast<size_t>(i)] = glm::dvec3(
                    p.x * m00 + p.y * m10 + p.z * m20 + m30,
                    p.x * m01 + p.y * m11 + p.z * m21 + m31,
                    p.x * m02 + p.y * m12 + p.z * m22 + m32
                );
            }
        }
    }

    // Commit geometry & scene: first time builds dynamic BVH, subsequent calls refit in-place
    if (geom_ && scene_) {
        rtcCommitGeometry(geom_);
        rtcCommitScene(scene_);
    }

    return MStatus::kSuccess;
}

MStatus EmbreeKernel::build(const MObject& meshObject, const MBoundingBox& /*bbox*/, const MMatrix& offsetMatrix)
{
    return update(meshObject, offsetMatrix);
}

void EmbreeKernel::collide(
    const EmbreeKernel& other,
    std::unordered_set<int>& outFacesA,
    std::unordered_set<int>& outFacesB
) const
{
    outFacesA.clear();
    outFacesB.clear();

    if (!scene_ || !other.scene_ || triToFaceId_.empty() || other.triToFaceId_.empty()) {
        return;
    }

    std::unique_ptr<std::atomic<uint8_t>[]> hitA(new std::atomic<uint8_t>[static_cast<size_t>(numPolygons_)]);
    std::unique_ptr<std::atomic<uint8_t>[]> hitB(new std::atomic<uint8_t>[static_cast<size_t>(other.numPolygons_)]);
    for (int i = 0; i < numPolygons_; ++i) {
        hitA[static_cast<size_t>(i)].store(0, std::memory_order_relaxed);
    }
    for (int i = 0; i < other.numPolygons_; ++i) {
        hitB[static_cast<size_t>(i)].store(0, std::memory_order_relaxed);
    }

    CollideContext ctx{ this, &other, hitA.get(), hitB.get() };
    rtcCollide(scene_, other.scene_, EmbreeKernel::collideCallback, &ctx);

    for (int i = 0; i < numPolygons_; ++i) {
        if (hitA[static_cast<size_t>(i)].load(std::memory_order_relaxed)) {
            outFacesA.insert(i);
        }
    }
    for (int i = 0; i < other.numPolygons_; ++i) {
        if (hitB[static_cast<size_t>(i)].load(std::memory_order_relaxed)) {
            outFacesB.insert(i);
        }
    }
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
