#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "utility.h"
#include "kernel/OctreeKernel.h"
#include "kernel/KDTreeKernel.h"
#include "kernel/EmbreeKernel.h"

// ============================================================================
// Independent Double-Precision Brute-Force Triangle-Triangle Oracle
// (Zero shared code with src/utility.h; uses pure Möller-Trumbore ray-segment
//  vs triangle intersection + independent 2D segment/point-in-triangle tests.)
// ============================================================================
namespace oracle {

struct Vec3 {
    double x, y, z;
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
};

static inline double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static inline double norm2(const Vec3& a) { return dot(a, a); }
static inline double norm(const Vec3& a) { return std::sqrt(norm2(a)); }

struct Vec2 { double x, y; };

static inline double orient2d(const Vec2& a, const Vec2& b, const Vec2& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

static inline bool onSegment2d(const Vec2& p, const Vec2& a, const Vec2& b, double eps) {
    if (std::fabs(orient2d(a, b, p)) > eps) return false;
    return p.x >= (std::min)(a.x, b.x) - eps && p.x <= (std::max)(a.x, b.x) + eps &&
           p.y >= (std::min)(a.y, b.y) - eps && p.y <= (std::max)(a.y, b.y) + eps;
}

static inline bool segmentsIntersect2d(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d, double eps) {
    double o1 = orient2d(a, b, c);
    double o2 = orient2d(a, b, d);
    double o3 = orient2d(c, d, a);
    double o4 = orient2d(c, d, b);

    if (((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
        ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))) {
        return true;
    }
    if (onSegment2d(c, a, b, eps)) return true;
    if (onSegment2d(d, a, b, eps)) return true;
    if (onSegment2d(a, c, d, eps)) return true;
    if (onSegment2d(b, c, d, eps)) return true;
    return false;
}

static inline bool pointInTri2d(const Vec2& p, const Vec2& a, const Vec2& b, const Vec2& c, double eps) {
    double o1 = orient2d(a, b, p);
    double o2 = orient2d(b, c, p);
    double o3 = orient2d(c, a, p);
    bool hasNeg = (o1 < -eps) || (o2 < -eps) || (o3 < -eps);
    bool hasPos = (o1 >  eps) || (o2 >  eps) || (o3 >  eps);
    return !(hasNeg && hasPos);
}

static bool coplanarTrisIntersect(const Vec3 a[3], const Vec3 b[3], const Vec3& n, double scale) {
    // Drop dominant normal axis
    double ax = std::fabs(n.x), ay = std::fabs(n.y), az = std::fabs(n.z);
    auto proj = [&](const Vec3& v) -> Vec2 {
        if (ax >= ay && ax >= az) return {v.y, v.z};
        if (ay >= ax && ay >= az) return {v.x, v.z};
        return {v.x, v.y};
    };
    Vec2 A[3] = { proj(a[0]), proj(a[1]), proj(a[2]) };
    Vec2 B[3] = { proj(b[0]), proj(b[1]), proj(b[2]) };
    double eps = 1e-10 * scale * scale;

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (segmentsIntersect2d(A[i], A[(i + 1) % 3], B[j], B[(j + 1) % 3], eps)) {
                return true;
            }
        }
    }
    for (int i = 0; i < 3; ++i) {
        if (pointInTri2d(A[i], B[0], B[1], B[2], eps)) return true;
        if (pointInTri2d(B[i], A[0], A[1], A[2], eps)) return true;
    }
    return false;
}

// Segment p0->p1 vs non-degenerate triangle t[0..2] (Möller-Trumbore)
static bool segmentIntersectsTri3d(const Vec3& p0, const Vec3& p1, const Vec3 t[3], double eps) {
    Vec3 dir = p1 - p0;
    Vec3 e1 = t[1] - t[0];
    Vec3 e2 = t[2] - t[0];
    Vec3 h = cross(dir, e2);
    double det = dot(e1, h);
    if (std::fabs(det) <= 1e-15 * norm(dir) * norm(e1) * norm(e2)) {
        return false; // parallel segment; handled by coplanar or opposite-tri edge test
    }
    double invDet = 1.0 / det;
    Vec3 s = p0 - t[0];
    double u = invDet * dot(s, h);
    if (u < -eps || u > 1.0 + eps) return false;
    Vec3 q = cross(s, e1);
    double v = invDet * dot(dir, q);
    if (v < -eps || u + v > 1.0 + eps) return false;
    double tt = invDet * dot(e2, q);
    return tt >= -eps && tt <= 1.0 + eps;
}

static bool triTriIntersect(const MPoint& a0, const MPoint& a1, const MPoint& a2,
                            const MPoint& b0, const MPoint& b1, const MPoint& b2) {
    Vec3 A[3] = {
        {0.0, 0.0, 0.0},
        {a1.x - a0.x, a1.y - a0.y, a1.z - a0.z},
        {a2.x - a0.x, a2.y - a0.y, a2.z - a0.z}
    };
    Vec3 B[3] = {
        {b0.x - a0.x, b0.y - a0.y, b0.z - a0.z},
        {b1.x - a0.x, b1.y - a0.y, b1.z - a0.z},
        {b2.x - a0.x, b2.y - a0.y, b2.z - a0.z}
    };

    auto maxEdge2 = [](const Vec3 t[3]) {
        return (std::max)({ norm2(t[1] - t[0]), norm2(t[2] - t[1]), norm2(t[0] - t[2]) });
    };
    double sA2 = maxEdge2(A);
    double sB2 = maxEdge2(B);
    Vec3 na = cross(A[1] - A[0], A[2] - A[0]);
    Vec3 nb = cross(B[1] - B[0], B[2] - B[0]);
    if (sA2 <= 0.0 || norm2(na) <= 1e-24 * sA2 * sA2) return false;
    if (sB2 <= 0.0 || norm2(nb) <= 1e-24 * sB2 * sB2) return false;

    double scale = (std::max)(std::sqrt(sA2), std::sqrt(sB2));
    Vec3 una = na * (1.0 / norm(na));
    Vec3 unb = nb * (1.0 / norm(nb));

    // Check coplanarity ONLY when normals are parallel
    double dLen = norm(cross(una, unb));
    if (dLen <= 1e-9) {
        double coordScaleB = (std::max)({ std::sqrt(sB2), norm(B[0]), norm(B[1]), norm(B[2]) });
        double planeEps = 1e-12 * coordScaleB;
        double dB0 = std::fabs(dot(una, B[0]));
        double dB1 = std::fabs(dot(una, B[1]));
        double dB2 = std::fabs(dot(una, B[2]));
        if (dB0 <= planeEps && dB1 <= planeEps && dB2 <= planeEps) {
            return coplanarTrisIntersect(A, B, una, scale);
        }
        return false;
    }

    // Two non-coplanar triangles intersect iff at least one edge of A intersects B
    // or at least one edge of B intersects A.
    const double baryEps = 1e-9;
    for (int i = 0; i < 3; ++i) {
        if (segmentIntersectsTri3d(A[i], A[(i + 1) % 3], B, baryEps)) return true;
        if (segmentIntersectsTri3d(B[i], B[(i + 1) % 3], A, baryEps)) return true;
    }
    return false;
}

static std::pair<std::set<int>, std::set<int>> bruteForceMeshes(const TestMeshData& meshA, const TestMeshData& meshB) {
    std::set<int> facesA, facesB;
    for (size_t fa = 0; fa < meshA.faces.size(); ++fa) {
        for (const auto& ta : meshA.faces[fa].tris) {
            for (size_t fb = 0; fb < meshB.faces.size(); ++fb) {
                for (const auto& tb : meshB.faces[fb].tris) {
                    if (triTriIntersect(ta[0], ta[1], ta[2], tb[0], tb[1], tb[2])) {
                        facesA.insert((int)fa);
                        facesB.insert((int)fb);
                    }
                }
            }
        }
    }
    return {facesA, facesB};
}

} // namespace oracle

// ============================================================================
// Test Harness
// ============================================================================
static int g_failures = 0;
static int g_checks = 0;

#define CHECK_EQ(expr, expected, msg) do { \
    ++g_checks; \
    auto _v = (expr); \
    auto _e = (expected); \
    if (_v != _e) { \
        ++g_failures; \
        std::cerr << "[FAIL] " << (msg) << " (got " << _v << ", expected " << _e << ")\n"; \
    } \
} while(0)

static MBoundingBox computeMeshBBox(const TestMeshData& m) {
    MBoundingBox b;
    for (const auto& f : m.faces)
        for (const auto& t : f.tris)
            for (int i = 0; i < 3; ++i) b.expand(t[i]);
    return b;
}

static void checkAllKernelsAgainstOracle(const std::string& sceneName, const TestMeshData& meshA, const TestMeshData& meshB) {
    auto expected = oracle::bruteForceMeshes(meshA, meshB);
    MObject objA(&meshA);
    MObject objB(&meshB);
    MBoundingBox boxA = computeMeshBBox(meshA);
    MBoundingBox boxB = computeMeshBBox(meshB);
    MMatrix ident;

    auto runKernel = [&](const std::string& kName,
                         std::unique_ptr<SpatialDivisionKernel> kA,
                         std::unique_ptr<SpatialDivisionKernel> kB) {
        CHECK_EQ(kA->build(objA, boxA, ident) == MS::kSuccess, true, sceneName + " / " + kName + " build A");
        CHECK_EQ(kB->build(objB, boxB, ident) == MS::kSuccess, true, sceneName + " / " + kName + " build B");

        // Mode 0: K2T
        std::set<int> k2tA, k2tB;
        for (size_t fb = 0; fb < meshB.faces.size(); ++fb) {
            for (size_t tb = 0; tb < meshB.faces[fb].tris.size(); ++tb) {
                const auto& pts = meshB.faces[fb].tris[tb];
                TriangleData tri((int)fb, (int)tb, pts[0], pts[1], pts[2]);
                auto hits = kA->intersectKernelTriangle(tri);
                for (const auto& h : hits) {
                    k2tA.insert(h.faceIndex);
                    k2tB.insert((int)fb);
                }
            }
        }
        ++g_checks;
        if (k2tA != expected.first || k2tB != expected.second) {
            ++g_failures;
            std::cerr << "[FAIL] " << sceneName << " / " << kName << " K2T mismatch: "
                      << "got (" << k2tA.size() << "," << k2tB.size() << ") vs oracle ("
                      << expected.first.size() << "," << expected.second.size() << ")\n";
        }

        // Mode 1: K2K
        auto pairs = kA->intersectKernelKernel(*kB);
        std::set<int> k2kA, k2kB;
        for (const auto& t : pairs.first) k2kA.insert(t.faceIndex);
        for (const auto& t : pairs.second) k2kB.insert(t.faceIndex);
        ++g_checks;
        if (k2kA != expected.first || k2kB != expected.second) {
            ++g_failures;
            std::cerr << "[FAIL] " << sceneName << " / " << kName << " K2K mismatch: "
                      << "got (" << k2kA.size() << "," << k2kB.size() << ") vs oracle ("
                      << expected.first.size() << "," << expected.second.size() << ")\n";
        }
    };

    runKernel("Octree", std::make_unique<OctreeKernel>(), std::make_unique<OctreeKernel>());
    runKernel("KDTree", std::make_unique<KDTreeKernel>(), std::make_unique<KDTreeKernel>());
    runKernel("Embree", std::make_unique<EmbreeKernel>(), std::make_unique<EmbreeKernel>());
}

static void testSelfIntersection() {
    using IndexedFace = TestMeshData::IndexedFace;
    auto triangle = [](int a, int b, int c) -> IndexedFace {
        return {{a, b, c}, {{a, b, c}}};
    };
    MMatrix identity;
    std::vector<int> hits;
    std::vector<glm::dvec3> lines;

    TestMeshData grid;
    grid.indexed = TestMeshData::IndexedMesh{
        {{0,0,0}, {1,0,0}, {2,0,0}, {0,1,0}, {1,1,0}, {2,1,0}},
        {triangle(0,1,3), triangle(3,1,4), triangle(1,2,4), triangle(4,2,5)}
    };
    EmbreeKernel gridKernel;
    CHECK_EQ(gridKernel.update(MObject(&grid), identity) == MS::kSuccess, true, "grid update");
    CHECK_EQ(gridKernel.collideSelf(hits), true, "grid self collision");
    CHECK_EQ(hits.empty(), true, "grid has no self intersections");

    TestMeshData folded;
    folded.indexed = TestMeshData::IndexedMesh{
        {{0,0,0}, {4,0,0}, {0,4,0}, {1,1,-1}, {1,1,1}, {2,1,0}},
        {triangle(0,1,2), triangle(2,3,4), triangle(3,4,5)}
    };
    EmbreeKernel foldedKernel;
    CHECK_EQ(foldedKernel.update(MObject(&folded), identity) == MS::kSuccess, true, "folded mesh update");
    const std::vector<int> expected{0, 2};
    CHECK_EQ(foldedKernel.collideSelf(hits), true, "folded mesh face query");
    CHECK_EQ(hits == expected, true, "only nonadjacent piercing faces");
    CHECK_EQ(foldedKernel.collideSelf(hits, &lines), true, "folded mesh contour query");
    CHECK_EQ(hits == expected, true, "contour query excludes vertex neighbors");
    CHECK_EQ(lines.size(), 2u, "one piercing segment");
    if (lines.size() == 2) {
        if (lines[0].x > lines[1].x) std::swap(lines[0], lines[1]);
        CHECK_EQ(glm::length(lines[0] - glm::dvec3(1,1,0)) < 1e-12, true, "piercing segment start");
        CHECK_EQ(glm::length(lines[1] - glm::dvec3(2,1,0)) < 1e-12, true, "piercing segment end");
    }

    TestMeshData ngon;
    ngon.indexed = TestMeshData::IndexedMesh{
        folded.indexed->vertices,
        {{{0,1,2,3,4,5}, {{0,1,2}, {0,2,3}, {0,3,5}, {3,4,5}}}}
    };
    EmbreeKernel ngonKernel;
    CHECK_EQ(ngonKernel.update(MObject(&ngon), identity) == MS::kSuccess, true, "hexagon update");
    CHECK_EQ(ngonKernel.collideSelf(hits, &lines), true, "hexagon self collision");
    CHECK_EQ(hits.empty() && lines.empty(), true, "intra-polygon triangles excluded");
}

static void testFusedUpdateAndContours() {
    TestMeshData floor, cutters;
    floor.faces.push_back({{{MPoint(-0.0,0,0), MPoint(100,0,0), MPoint(0,100,0)}}});
    for (int i = 1; i <= 65; ++i) {
        cutters.faces.push_back({{{MPoint(i,1,-1), MPoint(i,1,1), MPoint(i,2,0)}}});
    }
    MMatrix matrix;
    matrix[3][0] = -3;
    MObject floorObject(&floor), cutterObject(&cutters);
    EmbreeKernel a, b;
    CHECK_EQ(a.update(floorObject, matrix) == MS::kSuccess, true, "fused triangle update");
    CHECK_EQ(a.lastStateHash(), getVertexChecksum64(floorObject, matrix), "fused odd float count");
    CHECK_EQ(a.commitCount(), 1u, "initial scene committed");
    matrix[3][1] = -0.0;
    CHECK_EQ(a.update(floorObject, matrix) == MS::kSuccess, true, "stationary fused update");
    CHECK_EQ(a.commitCount(), 1u, "stationary scene skips commit");
    matrix[3][0] = 3;
    CHECK_EQ(a.update(floorObject, matrix) == MS::kSuccess, true, "translated fused update");
    CHECK_EQ(a.commitCount(), 2u, "changed transform commits scene");
    CHECK_EQ(a.lastStateHash(), getVertexChecksum64(floorObject, matrix), "translated fused hash");
    CHECK_EQ(b.update(cutterObject, matrix) == MS::kSuccess, true, "contour cutters update");
    std::vector<int> facesA, facesB;
    std::vector<glm::dvec3> lines;
    for (int query = 0; query < 2; ++query) {
        CHECK_EQ(a.collide(b, facesA, facesB, &lines), true, "multi-batch contour query");
        CHECK_EQ(lines.size(), 130u, "all contour pairs collected once per query");
        std::set<double> positions;
        bool paired = true;
        for (size_t i = 1; i < lines.size(); i += 2) {
            const auto& start = lines[i - 1];
            const auto& end = lines[i];
            paired &= start.x == end.x && start.z == 0 && end.z == 0 &&
                      (std::min)(start.y, end.y) == 1 && (std::max)(start.y, end.y) == 2;
            positions.insert(start.x);
        }
        CHECK_EQ(paired, true, "worker buffers preserve segment endpoints");
        CHECK_EQ(positions.size(), 65u, "each cutter contributes its own contour");
    }
}

int main() {
    testFusedUpdateAndContours();
    testSelfIntersection();
    for (const double floorSize : {3.0, 1e6}) {
        const double width = floorSize == 3.0 ? 2.0 : 1e-4;
        const glm::dvec3 a0(0,0,0), a1(floorSize,0,0), a2(0,floorSize,0);
        const glm::dvec3 b0(1,1,-width), b1(1,1,width), b2(1+width,1,0);
        glm::dvec3 lo, hi;
        bool hasSegment;
        CHECK_EQ(intersectTriangleTriangleSegment(a0,a1,a2,b0,b1,b2,lo,hi,hasSegment), true, "piercing hit");
        CHECK_EQ(hasSegment, true, "piercing segment");
        if (hasSegment) {
            const double endX = (std::min)(floorSize - 1, 1 + width);
            CHECK_EQ(glm::length(lo - glm::dvec3(1,1,0)) < 1e-12, true, "lower endpoint");
            CHECK_EQ(glm::length(hi - glm::dvec3(endX,1,0)) < 1e-12, true, "upper endpoint");
            for (const auto& point : {lo, hi}) {
                CHECK_EQ(std::fabs(point.z) < 1e-12 && std::fabs(point.y - 1) < 1e-12, true, "both planes");
                CHECK_EQ(point.x >= 0 && point.y >= 0 && point.x + point.y <= floorSize, true, "inside floor");
                CHECK_EQ(point.x >= 1 && point.x <= 1 + width, true, "inside piercing triangle");
            }
        }
        const glm::dvec3 shift(0,0,2*width);
        CHECK_EQ(intersectTriangleTriangleSegment(a0,a1,a2,b0+shift,b1+shift,b2+shift,lo,hi,hasSegment),
                 false, "separated triangles");
        CHECK_EQ(hasSegment, false, "no segment after miss");
    }
    {
        TestMeshData floor, cutter;
        floor.faces.push_back({{{MPoint(0,0,0), MPoint(4,0,0), MPoint(0,4,0)}}});
        cutter.faces.push_back({{{MPoint(1,1,-1), MPoint(1,1,1), MPoint(2,1,0)},
                                 {MPoint(1,1,-1), MPoint(1,1,1), MPoint(0,1,0)}}});
        EmbreeKernel a, b;
        MMatrix ident;
        CHECK_EQ(a.update(MObject(&floor), ident) == MS::kSuccess, true, "floor update");
        CHECK_EQ(b.update(MObject(&cutter), ident) == MS::kSuccess, true, "cutter update");
        std::vector<int> facesA, facesB;
        std::vector<glm::dvec3> lines;
        CHECK_EQ(a.collide(b, facesA, facesB, &lines), true, "collect contour lines");
        CHECK_EQ(facesA.size() == 1 && facesB.size() == 1, true, "unique faces with contours");
        CHECK_EQ(lines.size(), 4u, "both segments on the same marked faces");
        if (lines.size() == 4) {
            std::sort(lines.begin(), lines.end(), [](const auto& l, const auto& r) { return l.x < r.x; });
            const double x[] = {0, 1, 1, 2};
            for (size_t i = 0; i < 4; ++i)
                CHECK_EQ(glm::length(lines[i] - glm::dvec3(x[i],1,0)) < 1e-12, true, "collected endpoint");
        }
    }

    // ------------------------------------------------------------------------
    // 1. Narrow-phase unit counterexamples (src/utility.h vs oracle)
    // ------------------------------------------------------------------------
    auto checkPair = [](const std::string& name,
                        const MPoint& a0, const MPoint& a1, const MPoint& a2,
                        const MPoint& b0, const MPoint& b1, const MPoint& b2,
                        bool expected) {
        bool oRes = oracle::triTriIntersect(a0, a1, a2, b0, b1, b2);
        bool uRes = intersectTriangleTriangle(a0, a1, a2, b0, b1, b2);
        CHECK_EQ(oRes, expected, "Oracle: " + name);
        CHECK_EQ(uRes, expected, "Utility: " + name);
        CHECK_EQ(uRes, oRes, "Utility==Oracle: " + name);
    };

    // 1a. Disjoint coplanar triangles (the old return true; bug!)
    checkPair("Disjoint coplanar XY",
              {0,0,0}, {1,0,0}, {0,1,0},
              {2,0,0}, {3,0,0}, {2,1,0}, false);
    checkPair("Disjoint coplanar XZ",
              {0,5,0}, {1,5,0}, {0,5,1},
              {5,5,5}, {6,5,5}, {5,5,6}, false);
    checkPair("Disjoint coplanar tilted",
              {0,0,0}, {1,1,0}, {0,1,1},
              {10,10,0}, {11,11,0}, {10,11,1}, false);

    // 1b. Overlapping coplanar triangles
    checkPair("Overlapping coplanar partial",
              {0,0,0}, {2,0,0}, {0,2,0},
              {0.5,0.5,0}, {3,0.5,0}, {0.5,3,0}, true);
    checkPair("Overlapping coplanar containment",
              {0,0,0}, {10,0,0}, {0,10,0},
              {1,1,0}, {2,1,0}, {1,2,0}, true);
    checkPair("Overlapping coplanar shared edge",
              {0,0,0}, {1,0,0}, {0,1,0},
              {1,0,0}, {0,1,0}, {1,1,0}, true);
    checkPair("Overlapping coplanar shared vertex",
              {0,0,0}, {1,0,0}, {0,1,0},
              {1,0,0}, {2,0,0}, {1,1,0}, true);

    // 1c. Edge-triangle interior penetration (FCD VT/EE counterexample!)
    checkPair("Edge-triangle interior penetration",
              {-10,-10,0}, {10,-10,0}, {0,10,0},
              {0,0,-5}, {0,0,5}, {0,20,0}, true);

    // 1d. Degenerate triangles
    checkPair("Degenerate collinear A vs normal B",
              {0,0,0}, {1,0,0}, {2,0,0},
              {0,-1,0}, {1,1,0}, {-1,1,0}, false);
    checkPair("Degenerate collapsed point A vs normal B",
              {0.2,0.2,0}, {0.2,0.2,0}, {0.2,0.2,0},
              {0,0,0}, {1,0,0}, {0,1,0}, false);
    checkPair("Degenerate both",
              {0,0,0}, {1,0,0}, {2,0,0},
              {0,0,0}, {0,1,0}, {0,2,0}, false);

    // 1e. Far coordinates (1e4 - 1e5)
    for (double base : {1e4, 1e5}) {
        checkPair("Far coords intersecting " + std::to_string((int)base),
                  {base, base, base}, {base + 1, base, base}, {base, base + 1, base},
                  {base + 0.25, base + 0.25, base - 0.5},
                  {base + 0.25, base + 0.25, base + 0.5},
                  {base + 0.5, base + 0.25, base}, true);
        checkPair("Far coords disjoint near-miss " + std::to_string((int)base),
                  {base, base, base}, {base + 1, base, base}, {base, base + 1, base},
                  {base, base, base + 1e-3}, {base + 1, base, base + 1e-3}, {base, base + 1, base + 1e-3}, false);
        checkPair("Far coords disjoint coplanar " + std::to_string((int)base),
                  {base, base, base}, {base + 1, base, base}, {base, base + 1, base},
                  {base + 2, base, base}, {base + 3, base, base}, {base + 2, base + 1, base}, false);
    }

    // 1f. Small-scale triangles (testing normalized dot-product epsilon)
    checkPair("Tiny scale 1e-3 parallel separated",
              {0,0,0}, {1e-3,0,0}, {0,1e-3,0},
              {0,0,1e-4}, {1e-3,0,1e-4}, {0,1e-3,1e-4}, false);
    checkPair("Tiny scale 1e-3 intersecting",
              {0,0,0}, {1e-3,0,0}, {0,1e-3,0},
              {2e-4,2e-4,-5e-4}, {2e-4,2e-4,5e-4}, {5e-4,2e-4,0}, true);

    // 1f-bis. Cross-scale counterexamples (mim-5ha.3: large floor vs tiny piercing / shallow-angle floating)
    checkPair("Cross-scale large floor vs tiny perpendicular piercing (no FN)",
              {0,0,0}, {1e6,0,0}, {0,1e6,0},
              {1,1,-1e-4}, {1,1,1e-4}, {1+1e-4,1,0}, true);
    checkPair("Cross-scale large floor vs tiny perpendicular piercing reversed (no FN)",
              {1,1,-1e-4}, {1,1,1e-4}, {1+1e-4,1,0},
              {0,0,0}, {1e6,0,0}, {0,1e6,0}, true);
    checkPair("Cross-scale large floor vs shallow-angle floating non-touching (no FP)",
              {0,0,0}, {1e6,0,0}, {0,1e6,0},
              {1,1,3e-6}, {2,1,3.5e-6}, {1,2,4e-6}, false);

    // 1f-ter. getVertexChecksum / getVertexChecksum64 sign-bit flip collision regressions (mim-5ha.2)
    {
        TestMeshData unitTri;
        unitTri.faces.push_back({{{MPoint(0, 0, 0), MPoint(1, 0, 0), MPoint(0, 1, 0)}}});
        MObject obj(&unitTri);

        MMatrix tPos, tNeg;
        tPos[3][0] = 5.0; tPos[3][1] = 0.0; tPos[3][2] = 3.0;
        tNeg[3][0] = -5.0; tNeg[3][1] = 0.0; tNeg[3][2] = -3.0;
        CHECK_EQ(getVertexChecksum(obj, tPos) != getVertexChecksum(obj, tNeg), true,
                 "getVertexChecksum distinct for translate (5,0,3) vs (-5,0,-3)");
        CHECK_EQ(getVertexChecksum64(obj, tPos) != getVertexChecksum64(obj, tNeg), true,
                 "getVertexChecksum64 distinct for translate (5,0,3) vs (-5,0,-3)");

        MMatrix ident, scaleNeg;
        scaleNeg[0][0] = -1.0; scaleNeg[1][1] = 1.0; scaleNeg[2][2] = -1.0;
        CHECK_EQ(getVertexChecksum(obj, ident) != getVertexChecksum(obj, scaleNeg), true,
                 "getVertexChecksum distinct for identity vs scale(-1,1,-1)");
        CHECK_EQ(getVertexChecksum64(obj, ident) != getVertexChecksum64(obj, scaleNeg), true,
                 "getVertexChecksum64 distinct for identity vs scale(-1,1,-1)");

        // Topology hash parameter differentiates identical geometry with different topology hash
        CHECK_EQ(getVertexChecksum64(obj, ident, 111ULL) != getVertexChecksum64(obj, ident, 222ULL), true,
                 "getVertexChecksum64 incorporates topologyHash");
    }

    // 1g. Random narrow-phase stress test (500 pairs)
    {
        std::mt19937_64 rng(42);
        std::uniform_real_distribution<double> dist(-5.0, 5.0);
        auto randPt = [&]() -> MPoint { return {dist(rng), dist(rng), dist(rng)}; };
        for (int i = 0; i < 500; ++i) {
            MPoint a0 = randPt(), a1 = randPt(), a2 = randPt();
            MPoint b0 = randPt(), b1 = randPt(), b2 = randPt();
            bool oRes = oracle::triTriIntersect(a0, a1, a2, b0, b1, b2);
            bool uRes = intersectTriangleTriangle(a0, a1, a2, b0, b1, b2);
            CHECK_EQ(uRes, oRes, "Random narrow-phase pair #" + std::to_string(i));
        }
    }

    // ------------------------------------------------------------------------
    // 2. Spatial Kernel Regression Scenes (Octree, KDTree, Embree; K2T & K2K)
    // ------------------------------------------------------------------------

    // 2a. Spanning large-vs-small triangles (classic Octree & KDTree failure!)
    {
        TestMeshData coarseA, fineB;
        // Large triangles spanning [-10, 10]^3 plus extra small ones to force deep splits
        coarseA.faces.push_back({{{MPoint(-10, -10, 0), MPoint(10, -10, 0), MPoint(0, 10, 0)}}});
        coarseA.faces.push_back({{{MPoint(-10, 0, -10), MPoint(10, 0, -10), MPoint(0, 0, 10)}}});
        for (int i = 0; i < 40; ++i) {
            double x = -9.0 + (i % 8) * 2.5;
            double y = -9.0 + (i / 8) * 3.5;
            coarseA.faces.push_back({{{MPoint(x, y, 5.0), MPoint(x + 0.2, y, 5.0), MPoint(x, y + 0.2, 5.0)}}});
        }
        // Fine dense grid of small triangles piercing z=0 and y=0 in the middle of quadrants
        for (int ix = -4; ix <= 4; ++ix) {
            for (int iy = -4; iy <= 4; ++iy) {
                double cx = ix * 1.1 + 0.3;
                double cy = iy * 1.1 + 0.3;
                fineB.faces.push_back({{{MPoint(cx, cy, -0.5), MPoint(cx + 0.2, cy, 0.5), MPoint(cx, cy + 0.2, 0.5)}}});
            }
        }
        checkAllKernelsAgainstOracle("Spanning large-vs-small", coarseA, fineB);
        checkAllKernelsAgainstOracle("Spanning small-vs-large", fineB, coarseA);
    }

    // 2b. Coplanar disjoint & overlapping meshes
    {
        TestMeshData coplanarA, coplanarB;
        for (int i = 0; i < 25; ++i) {
            double x = i * 2.0;
            coplanarA.faces.push_back({{{MPoint(x, 0, 0), MPoint(x + 0.8, 0, 0), MPoint(x, 0.8, 0)}}});
            // Even i overlaps, odd i is disjoint in same plane
            double bx = (i % 2 == 0) ? (x + 0.2) : (x + 1.1);
            coplanarB.faces.push_back({{{MPoint(bx, 0, 0), MPoint(bx + 0.5, 0, 0), MPoint(bx, 0.5, 0)}}});
        }
        checkAllKernelsAgainstOracle("Coplanar mixed disjoint/overlap", coplanarA, coplanarB);
    }

    // 2c. Far coordinates mesh scene (1e5)
    {
        TestMeshData farA, farB;
        const double B = 1e5;
        for (int i = 0; i < 30; ++i) {
            double o = i * 1.0;
            farA.faces.push_back({{{MPoint(B + o, B, B), MPoint(B + o + 0.8, B, B), MPoint(B + o, B + 0.8, B)}}});
            if (i % 3 == 0) {
                // Piercing
                farB.faces.push_back({{{MPoint(B + o + 0.2, B + 0.2, B - 0.5),
                                        MPoint(B + o + 0.2, B + 0.2, B + 0.5),
                                        MPoint(B + o + 0.6, B + 0.2, B)}}});
            } else {
                // Near miss
                farB.faces.push_back({{{MPoint(B + o, B, B + 1e-2),
                                        MPoint(B + o + 0.8, B, B + 1e-2),
                                        MPoint(B + o, B + 0.8, B + 1e-2)}}});
            }
        }
        checkAllKernelsAgainstOracle("Far coordinates 1e5", farA, farB);
    }

    // 2d. Random 200-triangle vs 200-triangle stress test across all 3 kernels
    {
        std::mt19937_64 rng(12345);
        std::uniform_real_distribution<double> pos(-20.0, 20.0);
        std::uniform_real_distribution<double> sz(-3.0, 3.0);
        auto makeRandMesh = [&](int n) {
            TestMeshData m;
            for (int i = 0; i < n; ++i) {
                MPoint c(pos(rng), pos(rng), pos(rng));
                MPoint p0(c.x + sz(rng), c.y + sz(rng), c.z + sz(rng));
                MPoint p1(c.x + sz(rng), c.y + sz(rng), c.z + sz(rng));
                MPoint p2(c.x + sz(rng), c.y + sz(rng), c.z + sz(rng));
                m.faces.push_back({{{p0, p1, p2}}});
            }
            return m;
        };
        TestMeshData mA = makeRandMesh(200);
        TestMeshData mB = makeRandMesh(200);
        checkAllKernelsAgainstOracle("Random 200x200", mA, mB);
    }

    // 2e. EmbreeKernel lifecycle, dynamic Refit, topology change, & fast checksum tests
    {
        {
            EmbreeKernel unusedKernel; // Must not UB/crash on destruction!
            TriangleData probe(0, 0, {0,0,0}, {1,0,0}, {0,1,0});
            CHECK_EQ(unusedKernel.intersectKernelTriangle(probe).empty(), true, "Embree unused K2T");
        }
        {
            TestMeshData emptyMesh;
            MObject emptyObj(&emptyMesh);
            MBoundingBox emptyBox;
            MMatrix ident;
            EmbreeKernel ekA, ekB;
            CHECK_EQ(ekA.build(emptyObj, emptyBox, ident) == MS::kSuccess, true, "Embree empty build");
            CHECK_EQ(ekB.build(emptyObj, emptyBox, ident) == MS::kSuccess, true, "Embree empty build B");
            auto res = ekA.intersectKernelKernel(ekB);
            CHECK_EQ(res.first.empty() && res.second.empty(), true, "Embree empty K2K");
        }
        {
            TestMeshData moving, probe;
            moving.faces.push_back({{{MPoint(0, 0, 0), MPoint(1, 0, 0), MPoint(0, 1, 0)}}});
            probe.faces.push_back({{{MPoint(2, 0.2, -1), MPoint(2, 0.2, 1), MPoint(2.2, 0.2, 0)}}});
            MMatrix identity;
            EmbreeKernel movingKernel, probeKernel;
            CHECK_EQ(probeKernel.update(MObject(&probe), identity) == MS::kSuccess, true, "Guard probe build");

            auto checkFrame = [&](double width, uint64_t expectedBuilds) {
                moving.faces[0].tris[0][1].x = width;
                CHECK_EQ(movingKernel.update(MObject(&moving), identity) == MS::kSuccess, true, "Guard update");
                CHECK_EQ(movingKernel.rebuildCount(), expectedBuilds, "Guard full rebuild count");
                const auto expected = oracle::bruteForceMeshes(moving, probe);
                std::vector<int> hitsA, hitsB;
                CHECK_EQ(movingKernel.collide(probeKernel, hitsA, hitsB), true, "Guard collision");
                CHECK_EQ(std::set<int>(hitsA.begin(), hitsA.end()) == expected.first, true, "Guard oracle A");
                CHECK_EQ(std::set<int>(hitsB.begin(), hitsB.end()) == expected.second, true, "Guard oracle B");
            };
            checkFrame(1.0, 1);
            checkFrame(1.01, 1);
            checkFrame(6.0, 2);
            checkFrame(6.01, 2);
            checkFrame(1.0, 3);
        }
        // Persistent EmbreeKernel Dynamic Refit test: non-intersecting -> intersecting -> non-intersecting -> topology change
        {
            TestMeshData meshA, meshB;
            meshA.faces.push_back({{{MPoint(0, 0, 0), MPoint(2, 0, 0), MPoint(0, 2, 0)}}});
            meshB.faces.push_back({{{MPoint(0.5, 0.5, 5.0), MPoint(0.5, 0.5, 6.0), MPoint(1.5, 0.5, 5.5)}}});

            MMatrix ident;
            EmbreeKernel ekA, ekB;
            std::unordered_set<int> hitsA, hitsB;

            // Frame 0: separated (initial build)
            CHECK_EQ(ekA.update(MObject(&meshA), ident) == MS::kSuccess, true, "Refit frame 0 update A");
            CHECK_EQ(ekB.update(MObject(&meshB), ident) == MS::kSuccess, true, "Refit frame 0 update B");
            ekA.collide(ekB, hitsA, hitsB);
            CHECK_EQ(hitsA.empty() && hitsB.empty(), true, "Refit frame 0 disjoint");

            int chk0 = getVertexChecksum(MObject(&meshB), ident);

            // Frame 1: deform meshB vertices into piercing z=0 (same topology -> Refit path!)
            meshB.faces[0].tris[0] = {MPoint(0.5, 0.5, -1.0), MPoint(0.5, 0.5, 1.0), MPoint(1.5, 0.5, 0.0)};
            int chk1 = getVertexChecksum(MObject(&meshB), ident);
            CHECK_EQ(chk0 != chk1, true, "Fast checksum detects vertex deformation");

            CHECK_EQ(ekB.update(MObject(&meshB), ident) == MS::kSuccess, true, "Refit frame 1 update B");
            ekA.collide(ekB, hitsA, hitsB);
            CHECK_EQ(hitsA.size() == 1 && hitsB.size() == 1, true, "Refit frame 1 intersecting");

            // Frame 2: deform meshB back out (same topology -> Refit path!)
            meshB.faces[0].tris[0] = {MPoint(0.5, 0.5, 3.0), MPoint(0.5, 0.5, 4.0), MPoint(1.5, 0.5, 3.5)};
            CHECK_EQ(ekB.update(MObject(&meshB), ident) == MS::kSuccess, true, "Refit frame 2 update B");
            ekA.collide(ekB, hitsA, hitsB);
            CHECK_EQ(hitsA.empty() && hitsB.empty(), true, "Refit frame 2 disjoint again");

            // Frame 3: topology change (add a second face piercing meshA)
            meshB.faces.push_back({{{MPoint(0.25, 0.25, -0.5), MPoint(0.25, 0.25, 0.5), MPoint(0.75, 0.25, 0.0)}}});
            CHECK_EQ(ekB.update(MObject(&meshB), ident) == MS::kSuccess, true, "Refit frame 3 topo change update B");
            ekA.collide(ekB, hitsA, hitsB);
            CHECK_EQ(hitsA.count(0) == 1 && hitsB.count(1) == 1 && hitsB.size() == 1, true, "Refit frame 3 topo change hit face 1");
        }
    }

    std::cout << "Completed " << g_checks << " checks with " << g_failures << " failures.\n";
    return g_failures == 0 ? 0 : 1;
}
