#pragma once

#include "../SpatialDivisionKernel.h"
#include "../utility.h"

#include <glm/glm.hpp>

#include <maya/MPoint.h>
#include <maya/MStatus.h>
#include <maya/MMatrix.h>
#include <maya/MBoundingBox.h>

#include <embree4/rtcore.h>
#include <embree4/rtcore_geometry.h>
#include <embree4/rtcore_scene.h>

#include <cstdint>
#include <unordered_set>
#include <vector>

class EmbreeKernel : public SpatialDivisionKernel
{
public:
    EmbreeKernel() = default;
    ~EmbreeKernel() override;

    EmbreeKernel(const EmbreeKernel&) = delete;
    EmbreeKernel& operator=(const EmbreeKernel&) = delete;

    // Persistent dynamic refit update: reuses RTCDevice/RTCScene/RTCGeometry and topology
    // when mesh topology is unchanged, performing an in-place Embree BVH refit.
    MStatus update(const MObject& meshObject, const MMatrix& offsetMatrix);

    // High-performance Embree rtcCollide narrow-phase with per-face atomic early-out.
    void collide(
        const EmbreeKernel& other,
        std::unordered_set<int>& outFacesA,
        std::unordered_set<int>& outFacesB
    ) const;

    // SpatialDivisionKernel interface
    MStatus build(const MObject& meshObject, const MBoundingBox& bbox, const MMatrix& offsetMatrix) override;
    std::vector<TriangleData> intersectKernelTriangle(const TriangleData& triangle) const override;
    K2KIntersection intersectKernelKernel(SpatialDivisionKernel& otherKernel) const override;

    int numPolygons() const { return numPolygons_; }
    size_t numTriangles() const { return triToFaceId_.size(); }

private:
    static void boundsFunc(const struct RTCBoundsFunctionArguments* args);
    static void collideCallback(void* userPtr, struct RTCCollision* collisions, unsigned int num_collisions);

    void releaseScene();

    RTCDevice device_ = nullptr;
    RTCScene scene_ = nullptr;
    RTCGeometry geom_ = nullptr;
    unsigned int geomID_ = RTC_INVALID_GEOMETRY_ID;

    int numVertices_ = 0;
    int numPolygons_ = 0;
    int numFaceVertices_ = 0;

    std::vector<int> triIndices_;            // 3 vertex indices per triangle
    std::vector<int> triToFaceId_;           // polygon face ID per triangle
    std::vector<glm::dvec3> worldVertices_;  // contiguous world-space vertex positions
};
