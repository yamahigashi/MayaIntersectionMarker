/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/
#pragma once

#include "SpatialDivisionKernel.h"
#include "intersectionMarkerData.h"

#include <cstdint>
#include <list>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <maya/MDagPath.h>
#include <maya/MDataHandle.h>
#include <maya/MFnDependencyNode.h>
#include <maya/MPxNode.h>
#include <maya/MPxLocatorNode.h>
#include <maya/MObject.h>
#include <maya/MPlug.h>
#include <maya/MPointArray.h>
#include <maya/MString.h>
#include <maya/MTypeId.h>

#define MESH_A             "inMeshA"
#define MESH_B             "inMeshB"
#define OFFSET_MATRIX_A    "offsetMatrixA"
#define OFFSET_MATRIX_B    "offsetMatrixB"
#define REST_INTERSECTED   "restIntersected"
#define VERTEX_CHECKSUM_A  "vertexChecksumA"
#define VERTEX_CHECKSUM_B  "vertexChecksumB"
#define SHOW_MESH_A        "showMeshA"
#define SHOW_MESH_B        "showMeshB"

#define KERNEL             "kernel"
#define COLLISION_MODE     "collisionMode"
#define OUTPUT_INTERSECTED "outputIntersected"
#define OUT_MESH           "outMesh"
#define CACHE_SIZE         1024


struct pair_hash {
    template <class T1, class T2>
    std::size_t operator () (const std::pair<T1, T2>& p) const {
        std::size_t h1 = std::hash<T1>{}(p.first);
        std::size_t h2 = std::hash<T2>{}(p.second);
        h1 ^= h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2);
        return h1;
    }
};

struct CacheKeyType {
    uint64_t checkA;
    uint64_t checkB;
    short kernelType;
    short collisionMode;
    bool showContourLines;
    bool selfIntersection;

    bool operator==(const CacheKeyType& other) const {
        return checkA == other.checkA &&
               checkB == other.checkB &&
               kernelType == other.kernelType &&
               collisionMode == other.collisionMode &&
               showContourLines == other.showContourLines &&
               selfIntersection == other.selfIntersection;
    }
};

struct CacheKeyHash {
    std::size_t operator()(const CacheKeyType& k) const {
        uint64_t h = 0x243f6a8885a308d3ULL;
        h = hashCombine64(h, k.checkA);
        h = hashCombine64(h, k.checkB);
        const uint64_t packed =
            (static_cast<uint64_t>(static_cast<uint16_t>(k.kernelType)) << 16) |
            static_cast<uint64_t>(static_cast<uint16_t>(k.collisionMode));
        h = hashCombine64(h, packed | (static_cast<uint64_t>(k.showContourLines) << 32));
        h = hashCombine64(h, k.selfIntersection);
        return static_cast<std::size_t>(splitmix64(h));
    }
};


// Compact cache payload using contiguous vectors instead of unordered_sets
struct CacheResultType {
    std::vector<int> facesA;
    std::vector<int> facesB;
    std::vector<std::vector<int>> extraFacesB;
    std::vector<glm::dvec3> linePoints;
};


template <typename KeyType, typename ValueType, typename HashFunc>
class LRUCache {
private:
    size_t max_size_;
    mutable std::mutex mutex_;
    std::list<std::pair<KeyType, ValueType>> list_;
    std::unordered_map<KeyType, typename std::list<std::pair<KeyType, ValueType>>::iterator, HashFunc> map_;

public:
    explicit LRUCache(size_t max_size) : max_size_(max_size) {}

    void put(const KeyType& key, const ValueType& value)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto iter = map_.find(key);
        if (iter != map_.end())
        {
            iter->second->second = value;
            list_.splice(list_.begin(), list_, iter->second);
        }
        else
        {
            list_.emplace_front(key, value);
            map_[key] = list_.begin();

            if (list_.size() > max_size_) {
                map_.erase(list_.back().first);
                list_.pop_back();
            }
        }
    }

    bool tryGet(const KeyType& key, ValueType& outValue)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto iter = map_.find(key);
        if (iter != map_.end())
        {
            list_.splice(list_.begin(), list_, iter->second);
            outValue = iter->second->second;
            return true;
        }
        return false;
    }

    ValueType get(const KeyType& key)
    {
        ValueType result;
        if (tryGet(key, result)) {
            return result;
        }
        throw std::out_of_range("Key not found in cache");
    }

    void clear()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        list_.clear();
        map_.clear();
    }
};

using CacheType = LRUCache<CacheKeyType, CacheResultType, CacheKeyHash>;


class EmbreeKernel;

class IntersectionMarkerNode : public MPxLocatorNode
{
public:
                        IntersectionMarkerNode();
                        ~IntersectionMarkerNode() override;

    static     void*    creator();
    static  MStatus     initialize();
               void     postConstructor() override;
            MStatus     postEvaluation(const MDGContext& context, const MEvaluationNode& evaluationNode, PostEvaluationType evalType) override;
            MStatus     compute(const MPlug &plug, MDataBlock &dataBlock) override;

    std::shared_ptr<SpatialDivisionKernel> getActiveKernel() const;
    std::shared_ptr<SpatialDivisionKernel> createKernel(short kernelValue) const;
            MStatus     checkIntersections(
                            const MObject &meshBObject,
                            const std::shared_ptr<SpatialDivisionKernel>& kernel,
                            const MMatrix& offset,
                            std::vector<int>& outFacesA,
                            std::vector<int>& outFacesB) const;
            MStatus     preEvaluation(const MDGContext& context, const MEvaluationNode& evaluationNode) override;
            MStatus     setDependentsDirty(const MPlug& plug, MPlugArray& plugArray) override;
            MStatus     getInputDagMesh(const MObject inputAttr, MFnMesh &outMesh) const;
            MStatus     getOffsetMatrix(const MObject inputAttr, MMatrix &outMatrix) const;
            MStatus     getChecksumA(int &outChecksum) const;
            MStatus     getChecksumB(int &outChecksum) const;
            MStatus     getSmoothMode(const MObject inputAttr, int &outSmoothMode) const;

    // Thread-safe render state accessors for IntersectionMarkerDrawOverride
               void     getRenderChecksums(uint64_t& outCheckA, uint64_t& outCheckB) const;
               bool     hasIntersectedFaces(bool showA, bool showB) const;
               bool     buildDrawTrianglesFromEmbreeCache(bool showA, bool showB, MPointArray& outTrianglesA, MPointArray& outTrianglesB, MPointArray& outLines) const;
               void     copyIntersectedFaceIds(std::vector<int>& outFacesA, std::vector<int>& outFacesB) const;

             MPlug      meshAPlug() const { return MPlug(thisMObject(), meshA); }
             MPlug      meshBPlug() const { return MPlug(thisMObject(), meshB); }

public:
    static MObject      meshA;
    static MObject      meshB;
    static MObject      smoothMeshA;
    static MObject      smoothMeshB;
    static MObject      offsetMatrixA;
    static MObject      offsetMatrixB;
    static MObject      extraMeshesB;
    static MObject      extraMeshB;
    static MObject      extraSmoothMeshB;
    static MObject      extraSmoothModeB;
    static MObject      extraSmoothLevelB;
    static MObject      extraOffsetMatrixB;
    static MObject      restIntersected;

    static MObject      vertexChecksumA;
    static MObject      vertexChecksumB;
    static MObject      showMeshA;
    static MObject      showMeshB;
    static MObject      xrayMode;
    static MObject      colorA;
    static MObject      colorB;
    static MObject      opacity;
    static MObject      selfIntersection;
    static MObject      showContourLines;
    static MObject      contourColor;
    static MObject      contourLineWidth;
    static MObject      kernelType;
    static MObject      collisionMode;

    static MObject      smoothModeA;
    static MObject      smoothModeB;
    static MObject      smoothLevelA;
    static MObject      smoothLevelB;

    static MObject      outputIntersected;
    static MObject      outIntersectedFacesA;
    static MObject      outIntersectedFacesB;

    static MString      NODE_NAME;
    static MTypeId      NODE_ID;

    static MString      drawDbClassification;
    static MString      drawRegistrantId;

private:
    // Per-node 64-bit LRU cache (eliminates cross-scene leaks and cross-node contention)
    CacheType           cache_{CACHE_SIZE};

    // Guarded by stateMutex_ for Parallel EM / Cached Playback + VP2 DrawOverride safety
    mutable std::mutex  stateMutex_;
    std::unique_ptr<EmbreeKernel> embreeA_;
    std::unique_ptr<EmbreeKernel> embreeB_;
    std::vector<std::unique_ptr<EmbreeKernel>> extraEmbreeB_;
    std::vector<std::vector<int>> extraHitFacesB_;
    std::vector<int>    hitFacesA_;
    std::vector<int>    hitFacesB_;
    std::vector<glm::dvec3> linePoints_;
    uint64_t            lastRenderCheckA_ = 0;
    uint64_t            lastRenderCheckB_ = 0;
    short               lastKernelType_ = -1;
    short               lastCollisionMode_ = -1;
    bool                hasComputed_ = false;
};
