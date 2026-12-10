#pragma once

#include "../SpatialDivisionKernel.h"
#include "../utility.h"

#include <glm/glm.hpp>

#include <maya/MPoint.h>
#include <maya/MStatus.h>
#include <maya/MMatrix.h>
#include <maya/MBoundingBox.h>
#include <maya/MFnMesh.h>

#include <embree4/rtcore.h>
#include <embree4/rtcore_geometry.h>
#include <embree4/rtcore_scene.h>

#include <cstdint>
#include <memory>
#include <unordered_set>
#include <vector>

class EmbreeKernel : public SpatialDivisionKernel
{
public:
    EmbreeKernel() = default;
    ~EmbreeKernel() override;

    EmbreeKernel(const EmbreeKernel&) = delete;
    EmbreeKernel& operator=(const EmbreeKernel&) = delete;

    // Persistent dynamic refit update: reuses shared RTCDevice and per-kernel
    // RTCScene/RTCGeometry when mesh topology is unchanged, performing an in-place
    // Embree BVH refit (or skipping completely when stateHash matches).
    MStatus update(const MFnMesh& meshFn, const MMatrix& offsetMatrix, uint64_t stateHash = 0);
    MStatus update(const MObject& meshObject, const MMatrix& offsetMatrix, uint64_t stateHash = 0);

    // High-performance Embree rtcCollide narrow-phase with world AABB early-out
    // and per-face atomic deduplication. Returns false on Embree API error.
    bool collide(
        const EmbreeKernel& other,
        std::vector<int>& outFacesA,
        std::vector<int>& outFacesB,
        std::vector<glm::dvec3>* outLinePoints = nullptr
    ) const;

    bool collide(
        const EmbreeKernel& other,
        std::unordered_set<int>& outFacesA,
        std::unordered_set<int>& outFacesB
    ) const;

    bool collideSelf(std::vector<int>& outFaces, std::vector<glm::dvec3>* outLinePoints = nullptr) const;

    // SpatialDivisionKernel interface
    MStatus build(const MObject& meshObject, const MBoundingBox& bbox, const MMatrix& offsetMatrix) override;
    std::vector<TriangleData> intersectKernelTriangle(const TriangleData& triangle) const override;
    K2KIntersection intersectKernelKernel(SpatialDivisionKernel& otherKernel) const override;

    int numPolygons() const { return numPolygons_; }
    size_t numTriangles() const { return triToFaceId_.size(); }
    uint64_t commitCount() const { return commitCount_; }
    uint64_t rebuildCount() const { return rebuildCount_; }
    uint64_t lastStateHash() const { return lastStateHash_; }
    uint64_t topologyHash() const { return topologyHash_; }
    const std::vector<glm::dvec3>& worldVertices() const { return worldVertices_; }
    const std::vector<uint32_t>& triIndices() const { return triIndices_; }
    const std::vector<int>& triToFaceId() const { return triToFaceId_; }
    const MBoundingBox& worldBounds() const { return worldBounds_; }
    bool hasGeometry() const { return scene_ != nullptr && geom_ != nullptr && !triToFaceId_.empty(); }

private:
    static void boundsFunc(const struct RTCBoundsFunctionArguments* args);
    static void selfCollideCallback(void* userPtr, struct RTCCollision* collisions, unsigned int count);
    template<bool CollectLines, bool Self = false>
    static void collideCallback(void* userPtr, struct RTCCollision* collisions, unsigned int num_collisions);

    RTCDevice device() const { return static_cast<RTCDevice>(deviceOwner_.get()); }
    void releaseScene();

    std::shared_ptr<void> deviceOwner_;
    RTCScene scene_ = nullptr;
    RTCGeometry geom_ = nullptr;
    unsigned int geomID_ = RTC_INVALID_GEOMETRY_ID;

    int numVertices_ = 0;
    int numPolygons_ = 0;
    int numFaceVertices_ = 0;
    uint64_t topologyHash_ = 0;
    uint64_t lastStateHash_ = 0;

    double buildSurfaceArea_ = 0.0;
    uint64_t commitCount_ = 0;
    uint64_t rebuildCount_ = 0;
    MBoundingBox worldBounds_;
    std::vector<uint32_t> triIndices_;       // 3 vertex indices per triangle
    std::vector<int> triToFaceId_;           // polygon face ID per triangle
    std::vector<glm::dvec3> worldVertices_;  // contiguous world-space vertex positions
};
