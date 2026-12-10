#pragma once
/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/

#include <glm/glm.hpp>

#include <vector>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <cfloat>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <maya/MGlobal.h>
#include <maya/MItMeshVertex.h>
#include <maya/MItMeshPolygon.h>
#include <maya/MIntArray.h>
#include <maya/MPointArray.h>
#include <maya/MFloatVector.h>
#include <maya/MFloatVectorArray.h>
#include <maya/MVector.h>
#include <maya/MFnMesh.h>
#include <maya/MStatus.h>
#include <maya/MPoint.h>
#include <maya/MMatrix.h>
#include <maya/MBoundingBox.h>

// https://github.com/embree/embree/blob/0fcb306c9176221219dd15e27fe0527ed334948f/common/sys/platform.h#L196
#if !defined(likely)
#if defined(_MSC_VER) && !defined(__INTEL_COMPILER) || defined(__SYCL_DEVICE_ONLY__)
#define   likely(expr) (expr)
#define unlikely(expr) (expr)
#else
#define   likely(expr) __builtin_expect((bool)(expr),true )
#define unlikely(expr) __builtin_expect((bool)(expr),false)
#endif
#endif

#if !defined(__forceinline) && !defined(_MSC_VER)
#define __forceinline inline
#endif

struct TriangleData
{
    int faceIndex;
    int triangleIndex;
    MPoint vertices[3];
    MBoundingBox bbox;

    TriangleData() = default;
    TriangleData(int faceIndex, int triangleIndex, MPoint v0, MPoint v1, MPoint v2)
        : faceIndex(faceIndex), triangleIndex(triangleIndex)
    {
        vertices[0] = v0;
        vertices[1] = v1;
        vertices[2] = v2;

        bbox.expand(v0);
        bbox.expand(v1);
        bbox.expand(v2);
    }

    MPoint center() const
    {
        return (vertices[0] + vertices[1] + vertices[2]) / 3.0;
    }
};

struct BoundingBox1D
{
    float min = FLT_MAX;
    float max = -FLT_MAX;

    void expand(float value)
    {
        if (value < min)
            min = value;
        if (value > max)
            max = value;
    }

    bool intersect(const BoundingBox1D& other) const
    {
        return (min <= other.max) && (max >= other.min);
    }
};


class PolyChecksum
{
public:
    PolyChecksum()
    {
        // for all possible byte values
        for (unsigned i = 0; i < 256; ++i)
        {
            unsigned long reg = i << 24;
            // for all bits in a byte
            for (int j = 0; j < 8; ++j)
            {
                bool topBit = (reg & 0x80000000) != 0;
                reg <<= 1;

                if (topBit)
                    reg ^= _key;
            }
            _table [i] = reg;
        }
    };

    virtual void        putBytes(void* bytes, size_t dataSize)
    {
        unsigned char* ptr = (unsigned char*) bytes;

        for (size_t i = 0; i < dataSize; i++)
        {
            unsigned byte = *(ptr + i);
            unsigned top = _register >> 24;
            top ^= byte;
            top &= 255;

            _register = (_register << 8) ^ _table [top];
        }
    }
    ;
    virtual int         getResult() const { return (int) _register; }

public:
    unsigned long       _table[256];
    unsigned long       _register = 0;
    unsigned long       _key = 0x04c11db7;
};


static inline uint64_t splitmix64(uint64_t x)
{
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

static inline uint64_t hashCombine64(uint64_t h, uint64_t v)
{
    h ^= splitmix64(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    return h;
}

static inline uint64_t getVertexChecksum64(
    const MFnMesh& meshFn,
    const MMatrix& offsetMatrix,
    uint64_t topologyHash = 0
)
{
    MStatus status;
    const int numVerts = meshFn.numVertices(&status);
    if (!status) {
        return 0;
    }
    const int numPolys = meshFn.numPolygons();
    const int numFaceVerts = meshFn.numFaceVertices();

    uint64_t h = 0x243f6a8885a308d3ULL;
    h = hashCombine64(h, static_cast<uint64_t>(numVerts));
    h = hashCombine64(h, static_cast<uint64_t>(numPolys));
    h = hashCombine64(h, static_cast<uint64_t>(numFaceVerts));
    if (topologyHash != 0) {
        h = hashCombine64(h, topologyHash);
    }

    const float* rawPts = meshFn.getRawPoints(&status);
    if (status && rawPts && numVerts > 0) {
        const size_t numFloats = static_cast<size_t>(numVerts) * 3;
        size_t i = 0;
        for (; i + 1 < numFloats; i += 2) {
            float f0 = rawPts[i];
            float f1 = rawPts[i + 1];
            if (f0 == 0.0f) f0 = 0.0f;
            if (f1 == 0.0f) f1 = 0.0f;
            uint32_t b0 = 0, b1 = 0;
            std::memcpy(&b0, &f0, sizeof(uint32_t));
            std::memcpy(&b1, &f1, sizeof(uint32_t));
            const uint64_t word = static_cast<uint64_t>(b0) | (static_cast<uint64_t>(b1) << 32);
            h = hashCombine64(h, word);
        }
        if (i < numFloats) {
            float f0 = rawPts[i];
            if (f0 == 0.0f) f0 = 0.0f;
            uint32_t b0 = 0;
            std::memcpy(&b0, &f0, sizeof(uint32_t));
            h = hashCombine64(h, static_cast<uint64_t>(b0));
        }
    } else if (numVerts > 0) {
        MPointArray points;
        if (meshFn.getPoints(points, MSpace::kObject)) {
            for (unsigned int i = 0; i < points.length(); ++i) {
                double px = points[i].x == 0.0 ? 0.0 : points[i].x;
                double py = points[i].y == 0.0 ? 0.0 : points[i].y;
                double pz = points[i].z == 0.0 ? 0.0 : points[i].z;
                uint64_t bx = 0, by = 0, bz = 0;
                std::memcpy(&bx, &px, sizeof(uint64_t));
                std::memcpy(&by, &py, sizeof(uint64_t));
                std::memcpy(&bz, &pz, sizeof(uint64_t));
                h = hashCombine64(h, bx);
                h = hashCombine64(h, by);
                h = hashCombine64(h, bz);
            }
        }
    }

    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            double val = offsetMatrix[r][c];
            if (val == 0.0) val = 0.0;
            uint64_t bits = 0;
            std::memcpy(&bits, &val, sizeof(uint64_t));
            h = hashCombine64(h, bits);
        }
    }

    return splitmix64(h);
}

static inline uint64_t getVertexChecksum64(
    const MObject& polyObject,
    const MMatrix& offsetMatrix,
    uint64_t topologyHash = 0
)
{
    MStatus status;
    MFnMesh meshFn(polyObject, &status);
    if (!status) {
        return 0;
    }
    return getVertexChecksum64(meshFn, offsetMatrix, topologyHash);
}

static inline int getVertexChecksum(MObject polyObject, MMatrix& offsetMatrix)
{
    const uint64_t h = getVertexChecksum64(polyObject, offsetMatrix);
    return static_cast<int>(h ^ (h >> 32));
}


static inline MVector computePlaneNormal(const MPoint& p1, const MPoint& p2, const MPoint& p3)
{
    MVector v1 = p2 - p1;
    MVector v2 = p3 - p1;
    return v1 ^ v2; // cross product gives the normal
}


static inline MVector computePlaneOrigin(const MPoint& p1, const MPoint& p2, const MPoint& p3)
{
    return (p1 + p2 + p3) / 3.0; // average gives the center of the triangle
}


static inline bool isEdgeIntersectingPlane(const MVector& planeNormal, const MVector& planeOrigin, const MPoint& edgeStart, const MPoint& edgeEnd)
{
    // calculate the dot products
    double dotProduct1 = MVector(edgeStart - planeOrigin) * planeNormal;
    double dotProduct2 = MVector(edgeEnd - planeOrigin) * planeNormal;

    // check if the edge crosses the plane
    return dotProduct1 * dotProduct2 < 0;
}


static inline bool isPointInTriangle(const MPoint& point, const MPoint vertices[])
{
    MVector v0 = vertices[2] - vertices[0];
    MVector v1 = vertices[1] - vertices[0];
    MVector v2 = point - vertices[0];

    double d00 = v0 * v0;
    double d01 = v0 * v1;
    double d11 = v1 * v1;
    double d20 = v2 * v0;
    double d21 = v2 * v1;

    double denom = d00 * d11 - d01 * d01;

    double v = (d11 * d20 - d01 * d21) / denom;
    double w = (d00 * d21 - d01 * d20) / denom;
    double u = 1.0 - v - w;

    // Check if point is in triangle
    return (v >= 0) && (w >= 0) && (u >= 0);
}


static inline MStatus offsetPolygon(MFnMesh& meshFn, unsigned int polyIndex, float thickness)
{
    MStatus status;

    MIntArray vertexIndices;
    status = meshFn.getPolygonVertices(polyIndex, vertexIndices);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    for (unsigned int i = 0; i < vertexIndices.length(); ++i) {
        MPoint point;
        status = meshFn.getPoint(vertexIndices[i], point, MSpace::kObject);

        if (status != MS::kSuccess) {
            continue;
        }

        MVector normal;
        status = meshFn.getVertexNormal(vertexIndices[i], true, normal, MSpace::kObject);
        CHECK_MSTATUS_AND_RETURN_IT(status);

        point += normal * thickness;
        meshFn.setPoint(vertexIndices[i], point, MSpace::kObject);
    }

    return MS::kSuccess;
}


static MPoint computeEdgePlaneIntersection(const MVector& planeNormal, const MVector& planeOrigin, const MPoint& edgeStart, const MPoint& edgeEnd)
{
    MVector edgeDirection = edgeEnd - edgeStart;
    double t = ((planeOrigin - edgeStart) * planeNormal) / (edgeDirection * planeNormal);
    return edgeStart + t * edgeDirection;
}


static bool isPointInsideTriangle(const MPoint& point, const TriangleData& triangle)
{
    MVector v0 = triangle.vertices[2] - triangle.vertices[0];
    MVector v1 = triangle.vertices[1] - triangle.vertices[0];
    MVector v2 = point - triangle.vertices[0];

    double dot00 = v0 * v0;
    double dot01 = v0 * v1;
    double dot02 = v0 * v2;
    double dot11 = v1 * v1;
    double dot12 = v1 * v2;

    double invDenom = 1.0 / (dot00 * dot11 - dot01 * dot01);
    double u = (dot11 * dot02 - dot01 * dot12) * invDenom;
    double v = (dot00 * dot12 - dot01 * dot02) * invDenom;

    return (u >= 0) && (v >= 0) && (u + v < 1);
}


__forceinline const double size(const MBoundingBox& bbox)
{
    double width = bbox.width();
    double height = bbox.height();
    double depth = bbox.depth();

    return 2.0 * (width * height + width * depth + height * depth);
}


__forceinline const double halfarea(const MBoundingBox& bbox)
{
    double width = bbox.width();
    double height = bbox.height();
    double depth = bbox.depth();

    return (width * height + width * depth + height * depth);
}


__forceinline const double area(const MBoundingBox& bbox)
{
    return 2.0 * halfarea(bbox);
}


__forceinline const MBoundingBox merge(const MBoundingBox& bbox1, const MBoundingBox& bbox2)
{
    MBoundingBox bbox = MBoundingBox(bbox1);
    bbox.expand(bbox2);
    return bbox;
}



__forceinline int maxDim( const MFloatVector& a )
{
    const MFloatVector b = MFloatVector(fabsf(a.x), fabsf(a.y), fabsf(a.z));
    if (b.x > b.y) {
        if (b.x > b.z) return 0; else return 2;
    } else {
        if (b.y > b.z) return 1; else return 2;
    }
}


__forceinline int maxDim( const glm::vec3& a )
{
    const glm::vec3 b = glm::vec3(fabsf(a.x), fabsf(a.y), fabsf(a.z));
    if (b.x > b.y) {
        if (b.x > b.z) return 0; else return 2;
    } else {
        if (b.y > b.z) return 1; else return 2;
    }
}

__forceinline int maxDim( const glm::dvec3& a )
{
    const double ax = std::fabs(a.x);
    const double ay = std::fabs(a.y);
    const double az = std::fabs(a.z);
    if (ax > ay) {
        if (ax > az) return 0; else return 2;
    } else {
        if (ay > az) return 1; else return 2;
    }
}


__forceinline float det(const glm::vec2& a, const glm::vec2& b) {
    return a.x * b.y - a.y * b.x;
}

__forceinline float computePointOnSegment(
        float pointA,
        float pointB,
        float ratioA,
        float ratioB
) {
    if (std::fabs(ratioA - ratioB) < std::numeric_limits<float>::epsilon()) {
        return 0.5f * (pointA + pointB);
    }

    float ratio = ratioA / (ratioA - ratioB);
    return glm::mix(pointA, pointB, ratio);
}



static inline bool point_line_side(
        const glm::vec2& p,
        const glm::vec2& a0,
        const glm::vec2& a1
) {
    return det(p-a0,a0-a1) >= 0.0f;
}

static inline bool point_inside_triangle(
        const glm::vec2& p,
        const glm::vec2& a,
        const glm::vec2& b,
        const glm::vec2& c
) {
    const bool pab = point_line_side(p,a,b); 
    const bool pbc = point_line_side(p,b,c);
    const bool pca = point_line_side(p,c,a);
    return pab == pbc && pab == pca;
}


static inline bool intersect_line_line(
        const glm::vec2& a0,
        const glm::vec2& a1,
        const glm::vec2& b0,
        const glm::vec2& b1
) {
    const bool different_sides0 = point_line_side(b0,a0,a1) != point_line_side(b1,a0,a1);
    const bool different_sides1 = point_line_side(a0,b0,b1) != point_line_side(a1,b0,b1);
    return different_sides0 && different_sides1;
}


static inline bool intersectTriangleTriangle (
    const glm::dvec2& a0,
    const glm::dvec2& a1,
    const glm::dvec2& a2,

    const glm::dvec2& b0,
    const glm::dvec2& b1,
    const glm::dvec2& b2
) {
    const glm::dvec2 triA[3] = { a0, a1, a2 };
    const glm::dvec2 triB[3] = { b0, b1, b2 };

    auto edgeScale2 = [](const glm::dvec2 t[3]) {
        const glm::dvec2 e0 = t[1] - t[0];
        const glm::dvec2 e1 = t[2] - t[1];
        const glm::dvec2 e2 = t[0] - t[2];
        return (std::max)({ glm::dot(e0, e0), glm::dot(e1, e1), glm::dot(e2, e2) });
    };

    const double scaleA2 = edgeScale2(triA);
    const double scaleB2 = edgeScale2(triB);
    const double areaA = std::fabs((a1.x - a0.x) * (a2.y - a0.y) - (a1.y - a0.y) * (a2.x - a0.x));
    const double areaB = std::fabs((b1.x - b0.x) * (b2.y - b0.y) - (b1.y - b0.y) * (b2.x - b0.x));
    if (scaleA2 <= 0.0 || areaA <= 1e-12 * scaleA2) return false;
    if (scaleB2 <= 0.0 || areaB <= 1e-12 * scaleB2) return false;

    const double scale = (std::max)(std::sqrt(scaleA2), std::sqrt(scaleB2));

    auto isSeparatingAxis = [&](const glm::dvec2& edge) -> bool {
        const glm::dvec2 axis(-edge.y, edge.x);
        const double axisLen = glm::length(axis);
        if (axisLen <= 0.0) return false;

        double minA = glm::dot(axis, triA[0]);
        double maxA = minA;
        for (int i = 1; i < 3; ++i) {
            const double p = glm::dot(axis, triA[i]);
            if (p < minA) minA = p;
            if (p > maxA) maxA = p;
        }

        double minB = glm::dot(axis, triB[0]);
        double maxB = minB;
        for (int i = 1; i < 3; ++i) {
            const double p = glm::dot(axis, triB[i]);
            if (p < minB) minB = p;
            if (p > maxB) maxB = p;
        }

        const double tol = 1e-11 * axisLen * scale;
        return (maxA < minB - tol) || (maxB < minA - tol);
    };

    for (int i = 0; i < 3; ++i) {
        if (isSeparatingAxis(triA[(i + 1) % 3] - triA[i])) return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (isSeparatingAxis(triB[(i + 1) % 3] - triB[i])) return false;
    }

    return true;
}

static inline bool intersectTriangleTriangle (
    const glm::vec2& a0,
    const glm::vec2& a1,
    const glm::vec2& a2,

    const glm::vec2& b0,
    const glm::vec2& b1,
    const glm::vec2& b2
) {
    return intersectTriangleTriangle(
        glm::dvec2(a0.x, a0.y),
        glm::dvec2(a1.x, a1.y),
        glm::dvec2(a2.x, a2.y),
        glm::dvec2(b0.x, b0.y),
        glm::dvec2(b1.x, b1.y),
        glm::dvec2(b2.x, b2.y)
    );
}


static inline bool intersectTriangleTriangle (
    const glm::dvec3& a0,
    const glm::dvec3& a1,
    const glm::dvec3& a2,

    const glm::dvec3& b0,
    const glm::dvec3& b1,
    const glm::dvec3& b2
) {
    // Shift to a local origin at a0 to preserve precision at far coordinates.
    const glm::dvec3 p0(0.0, 0.0, 0.0);
    const glm::dvec3 p1 = a1 - a0;
    const glm::dvec3 p2 = a2 - a0;
    const glm::dvec3 q0 = b0 - a0;
    const glm::dvec3 q1 = b1 - a0;
    const glm::dvec3 q2 = b2 - a0;

    // Check degeneracy (scale-invariant) and compute unit plane normals.
    const glm::dvec3 eA0 = p1;
    const glm::dvec3 eA1 = p2 - p1;
    const glm::dvec3 eA2 = -p2;
    const double scaleA2 = (std::max)({ glm::dot(eA0, eA0), glm::dot(eA1, eA1), glm::dot(eA2, eA2) });
    const glm::dvec3 Na = glm::cross(p1, p2);
    const double naLen2 = glm::dot(Na, Na);
    if (scaleA2 <= 0.0 || naLen2 <= 1e-24 * scaleA2 * scaleA2) {
        return false;
    }

    const glm::dvec3 eB0 = q1 - q0;
    const glm::dvec3 eB1 = q2 - q1;
    const glm::dvec3 eB2 = q0 - q2;
    const double scaleB2 = (std::max)({ glm::dot(eB0, eB0), glm::dot(eB1, eB1), glm::dot(eB2, eB2) });
    const glm::dvec3 Nb = glm::cross(eB0, q2 - q0);
    const double nbLen2 = glm::dot(Nb, Nb);
    if (scaleB2 <= 0.0 || nbLen2 <= 1e-24 * scaleB2 * scaleB2) {
        return false;
    }

    const glm::dvec3 na = Na / std::sqrt(naLen2);
    const glm::dvec3 nb = Nb / std::sqrt(nbLen2);
    const double scaleA = std::sqrt(scaleA2);
    const double scaleB = std::sqrt(scaleB2);

    // Per-plane distance tolerances scaled to each triangle's own local coordinates
    // so a giant triangle never swallows or clamps a tiny piercing triangle.
    const double coordScaleA = (std::max)({
        scaleA,
        glm::length(p0 - q0),
        glm::length(p1 - q0),
        glm::length(p2 - q0)
    });
    const double coordScaleB = (std::max)({
        scaleB,
        glm::length(q0),
        glm::length(q1),
        glm::length(q2)
    });
    const double epsA = 1e-12 * coordScaleA;
    const double epsB = 1e-12 * coordScaleB;

    // Signed distances from triangle A vertices to plane B.
    double da0 = glm::dot(nb, p0 - q0);
    double da1 = glm::dot(nb, p1 - q0);
    double da2 = glm::dot(nb, p2 - q0);
    if ((std::max)({ da0, da1, da2 }) < -epsA) return false;
    if ((std::min)({ da0, da1, da2 }) >  epsA) return false;

    // Signed distances from triangle B vertices to plane A (p0 is at origin).
    double db0 = glm::dot(na, q0);
    double db1 = glm::dot(na, q1);
    double db2 = glm::dot(na, q2);
    if ((std::max)({ db0, db1, db2 }) < -epsB) return false;
    if ((std::min)({ db0, db1, db2 }) >  epsB) return false;

    const glm::dvec3 D = glm::cross(na, nb);
    const double dLen = glm::length(D);

    // Only enter the 2D coplanar branch when the two triangle planes are actually parallel.
    if (unlikely(dLen <= 1e-9)) {
        const double coplanarTolB = 2.0 * epsB;
        if (std::fabs(db0) > coplanarTolB || std::fabs(db1) > coplanarTolB || std::fabs(db2) > coplanarTolB) {
            return false;
        }
        const unsigned int dz = static_cast<unsigned int>(maxDim(na));
        const unsigned int dx = (dz + 1) % 3;
        const unsigned int dy = (dx + 1) % 3;
        const glm::dvec2 A0(p0[dx], p0[dy]);
        const glm::dvec2 A1(p1[dx], p1[dy]);
        const glm::dvec2 A2(p2[dx], p2[dy]);
        const glm::dvec2 B0(q0[dx], q0[dy]);
        const glm::dvec2 B1(q1[dx], q1[dy]);
        const glm::dvec2 B2(q2[dx], q2[dy]);
        return intersectTriangleTriangle(A0, A1, A2, B0, B1, B2);
    }

    if (std::fabs(da0) <= epsA) da0 = 0.0;
    if (std::fabs(da1) <= epsA) da1 = 0.0;
    if (std::fabs(da2) <= epsA) da2 = 0.0;
    if (std::fabs(db0) <= epsB) db0 = 0.0;
    if (std::fabs(db1) <= epsB) db1 = 0.0;
    if (std::fabs(db2) <= epsB) db2 = 0.0;

    const glm::dvec3 dir = D / dLen;
    const double pa[3] = { glm::dot(dir, p0), glm::dot(dir, p1), glm::dot(dir, p2) };
    const double pb[3] = { glm::dot(dir, q0), glm::dot(dir, q1), glm::dot(dir, q2) };
    const double da[3] = { da0, da1, da2 };
    const double db[3] = { db0, db1, db2 };

    auto computeInterval = [](const double p[3], const double d[3], double& outMin, double& outMax) -> bool {
        outMin = (std::numeric_limits<double>::max)();
        outMax = -(std::numeric_limits<double>::max)();
        bool valid = false;
        auto expand = [&](double val) {
            if (val < outMin) outMin = val;
            if (val > outMax) outMax = val;
            valid = true;
        };
        for (int i = 0; i < 3; ++i) {
            const int j = (i + 1) % 3;
            const double di = d[i];
            const double dj = d[j];
            if (di == 0.0 && dj == 0.0) {
                expand(p[i]);
                expand(p[j]);
            } else if ((di <= 0.0 && dj >= 0.0) || (di >= 0.0 && dj <= 0.0)) {
                const double t = di / (di - dj);
                expand(p[i] + t * (p[j] - p[i]));
            }
        }
        return valid;
    };

    double baMin, baMax, bbMin, bbMax;
    if (!computeInterval(pa, da, baMin, baMax)) return false;
    if (!computeInterval(pb, db, bbMin, bbMax)) return false;

    const double intervalEps =
        1e-12 * (std::min)(scaleA, scaleB) +
        1e-13 * (std::max)({ std::fabs(baMin), std::fabs(baMax), std::fabs(bbMin), std::fabs(bbMax) });
    return (baMin <= bbMax + intervalEps) && (baMax >= bbMin - intervalEps);
}


static inline bool intersectTriangleTriangleSegment(
    const glm::dvec3& a0, const glm::dvec3& a1, const glm::dvec3& a2,
    const glm::dvec3& b0, const glm::dvec3& b1, const glm::dvec3& b2,
    glm::dvec3& outSeg0, glm::dvec3& outSeg1, bool& outHasSegment)
{
    outHasSegment = false;
    if (!intersectTriangleTriangle(a0, a1, a2, b0, b1, b2)) return false;

    const glm::dvec3 normalA = glm::cross(a1 - a0, a2 - a0);
    const glm::dvec3 normalB = glm::cross(b1 - b0, b2 - b0);
    const glm::dvec3 direction = glm::cross(normalA, normalB);
    const int axis = maxDim(direction);
    if (direction[axis] == 0.0) return true;

    // Clip against the actual planes. The hit predicate also accepts near contacts.
    auto slice = [axis](const glm::dvec3 (&v)[3], const glm::dvec3& origin,
                        const glm::dvec3& normal, glm::dvec3& lo, glm::dvec3& hi) {
        bool found = false;
        double d[3];
        for (int i = 0; i < 3; ++i) d[i] = glm::dot(normal, v[i] - origin);
        for (int i = 0; i < 3; ++i) {
            const int j = (i + 1) % 3;
            glm::dvec3 point;
            if (d[i] == 0.0) {
                point = v[i];
            } else if ((d[i] < 0 && d[j] > 0) || (d[i] > 0 && d[j] < 0)) {
                const int nearer = std::fabs(d[i]) < std::fabs(d[j]) ? i : j;
                const int farther = nearer == i ? j : i;
                point = v[nearer] + (v[farther] - v[nearer]) * (d[nearer] / (d[nearer] - d[farther]));
            } else {
                continue;
            }
            if (!found || point[axis] < lo[axis]) lo = point;
            if (!found || point[axis] > hi[axis]) hi = point;
            found = true;
        }
        return found;
    };

    const glm::dvec3 a[] = {a0, a1, a2}, b[] = {b0, b1, b2};
    glm::dvec3 loA, hiA, loB, hiB;
    if (slice(a, b0, normalB, loA, hiA) && slice(b, a0, normalA, loB, hiB)) {
        outSeg0 = loA[axis] > loB[axis] ? loA : loB;
        outSeg1 = hiA[axis] < hiB[axis] ? hiA : hiB;
        outHasSegment = outSeg1[axis] > outSeg0[axis];
    }
    return true;
}


static inline bool intersectTriangleTriangle (
    const glm::vec3& a0,
    const glm::vec3& a1,
    const glm::vec3& a2,

    const glm::vec3& b0,
    const glm::vec3& b1,
    const glm::vec3& b2
) {
    return intersectTriangleTriangle(
        glm::dvec3(a0.x, a0.y, a0.z),
        glm::dvec3(a1.x, a1.y, a1.z),
        glm::dvec3(a2.x, a2.y, a2.z),
        glm::dvec3(b0.x, b0.y, b0.z),
        glm::dvec3(b1.x, b1.y, b1.z),
        glm::dvec3(b2.x, b2.y, b2.z)
    );
}


static inline bool intersectTriangleTriangle (
    const MFloatVector& a0,
    const MFloatVector& a1,
    const MFloatVector& a2,

    const MFloatVector& b0,
    const MFloatVector& b1,
    const MFloatVector& b2
) {
    return intersectTriangleTriangle(
        glm::dvec3(a0.x, a0.y, a0.z),
        glm::dvec3(a1.x, a1.y, a1.z),
        glm::dvec3(a2.x, a2.y, a2.z),

        glm::dvec3(b0.x, b0.y, b0.z),
        glm::dvec3(b1.x, b1.y, b1.z),
        glm::dvec3(b2.x, b2.y, b2.z)
    );
}


static inline bool intersectTriangleTriangle (
    const MVector& a0,
    const MVector& a1,
    const MVector& a2,

    const MVector& b0,
    const MVector& b1,
    const MVector& b2
) {
    return intersectTriangleTriangle(
        glm::dvec3(a0.x, a0.y, a0.z),
        glm::dvec3(a1.x, a1.y, a1.z),
        glm::dvec3(a2.x, a2.y, a2.z),

        glm::dvec3(b0.x, b0.y, b0.z),
        glm::dvec3(b1.x, b1.y, b1.z),
        glm::dvec3(b2.x, b2.y, b2.z)
    );
}

static inline bool intersectTriangleTriangle (
    const MPoint& a0,
    const MPoint& a1,
    const MPoint& a2,

    const MPoint& b0,
    const MPoint& b1,
    const MPoint& b2
) {
    return intersectTriangleTriangle(
        glm::dvec3(a0.x, a0.y, a0.z),
        glm::dvec3(a1.x, a1.y, a1.z),
        glm::dvec3(a2.x, a2.y, a2.z),

        glm::dvec3(b0.x, b0.y, b0.z),
        glm::dvec3(b1.x, b1.y, b1.z),
        glm::dvec3(b2.x, b2.y, b2.z)
    );
}

static inline bool intersectTriangleTriangle (
    const TriangleData& a,
    const TriangleData& b
) {
    return intersectTriangleTriangle(
        a.vertices[0],
        a.vertices[1],
        a.vertices[2],

        b.vertices[0],
        b.vertices[1],
        b.vertices[2]
    );
}


static inline bool intersectBoxBox (
    const MBoundingBox& a,
    const MBoundingBox& b
) {
    return a.intersects(b);
}

static inline bool boxContainsAnyVertices (
    const MBoundingBox& box,
    const TriangleData& triangle
) {
    for (const MPoint& vertex : triangle.vertices) {
        if (box.contains(vertex)) {
            return true;
        }
    }
    return false;
}


static inline bool boxContainsAllVertices (
    const MBoundingBox& box,
    const TriangleData& triangle
) {
    for (const MPoint& vertex : triangle.vertices) {
        if (!box.contains(vertex)) {
            return false;
        }
    }
    return true;
}


static inline bool intersectBoxTriangle (
    const MBoundingBox& box,
    const TriangleData& triangle
) {

    // if any vertex is inside the box, return true
    if (boxContainsAnyVertices(box, triangle)) { return true; }

    // if no bounding box intersection, return false
    MBoundingBox triBox;
    triBox.expand(triangle.vertices[0]);
    triBox.expand(triangle.vertices[1]);
    triBox.expand(triangle.vertices[2]);
    if(!intersectBoxBox(box, triBox)){  return false; }

    const glm::vec3& a0 = glm::vec3(triangle.vertices[0].x, triangle.vertices[0].y, triangle.vertices[0].z);
    const glm::vec3& a1 = glm::vec3(triangle.vertices[1].x, triangle.vertices[1].y, triangle.vertices[1].z);
    const glm::vec3& a2 = glm::vec3(triangle.vertices[2].x, triangle.vertices[2].y, triangle.vertices[2].z);

    const glm::vec3& min = glm::vec3(box.min().x, box.min().y, box.min().z);
    const glm::vec3& max = glm::vec3(box.max().x, box.max().y, box.max().z);

    const glm::vec3& b0 = glm::vec3(min.x, min.y, min.z);
    const glm::vec3& b1 = glm::vec3(min.x, min.y, max.z);
    const glm::vec3& b2 = glm::vec3(min.x, max.y, min.z);
    const glm::vec3& b3 = glm::vec3(min.x, max.y, max.z);
    const glm::vec3& b4 = glm::vec3(max.x, min.y, min.z);
    const glm::vec3& b5 = glm::vec3(max.x, min.y, max.z);
    const glm::vec3& b6 = glm::vec3(max.x, max.y, min.z);
    const glm::vec3& b7 = glm::vec3(max.x, max.y, max.z);


    return intersectTriangleTriangle(a0,a1,a2, b0,b2,b6) ||
           intersectTriangleTriangle(a0,a1,a2, b0,b6,b4) ||

           intersectTriangleTriangle(a0,a1,a2, b0,b1,b3) ||
           intersectTriangleTriangle(a0,a1,a2, b0,b3,b2) ||

           intersectTriangleTriangle(a0,a1,a2, b0,b4,b5) ||
           intersectTriangleTriangle(a0,a1,a2, b0,b5,b1) ||

           intersectTriangleTriangle(a0,a1,a2, b7,b3,b1) ||
           intersectTriangleTriangle(a0,a1,a2, b7,b1,b5) ||

           intersectTriangleTriangle(a0,a1,a2, b7,b6,b2) ||
           intersectTriangleTriangle(a0,a1,a2, b7,b2,b3) ||

           intersectTriangleTriangle(a0,a1,a2, b7,b4,b6) ||
           intersectTriangleTriangle(a0,a1,a2, b7,b5,b4);

}

