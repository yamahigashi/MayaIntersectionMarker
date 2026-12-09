/**
    Copyright (c) 2023 Takayoshi Matsumoto
    You may use, distribute, or modify this code under the terms of the MIT license.
*/
#pragma once

#include "SpatialDivisionKernel.h"
#include "IntersectionMarkerData.h"

#include <string>
#include <vector>
#include <list>
#include <memory>
#include <mutex>
#include <utility> // for std::pair
#include <unordered_set>
#include <unordered_map>

#include <maya/MDagPath.h>
#include <maya/MDataHandle.h>
#include <maya/MFnDependencyNode.h>
#include <maya/MPxNode.h>
#include <maya/MPxLocatorNode.h>
#include <maya/MObject.h>
#include <maya/MPlug.h>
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
#define CACHE_SIZE         10000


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
    int checkA;
    int checkB;
    short kernelType;
    short collisionMode;

    bool operator==(const CacheKeyType& other) const {
        return checkA == other.checkA &&
               checkB == other.checkB &&
               kernelType == other.kernelType &&
               collisionMode == other.collisionMode;
    }
};

struct CacheKeyHash {
    std::size_t operator()(const CacheKeyType& k) const {
        std::size_t seed = std::hash<int>{}(k.checkA);
        auto combine = [&seed](std::size_t h) {
            seed ^= h + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2);
        };
        combine(std::hash<int>{}(k.checkB));
        combine(std::hash<short>{}(k.kernelType));
        combine(std::hash<short>{}(k.collisionMode));
        return seed;
    }
};



// The type for the value of the cache
struct CacheResultType {
    std::unordered_set<int> first;
    std::unordered_set<int> second;
};



template <typename KeyType, typename ValueType, typename HashFunc>
class LRUCache {
private:
    size_t max_size_;
    mutable std::mutex mutex_;
    std::list<std::pair<KeyType, ValueType>> list_;
    std::unordered_map<KeyType, typename std::list<std::pair<KeyType, ValueType>>::iterator, HashFunc> map_;

public:
    LRUCache(size_t max_size) : max_size_(max_size) {}

    void put(const KeyType& key, const ValueType& value)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto iter = map_.find(key);
        if (iter != map_.end())
        {
            // Update the existing value and move it to the front of the list
            iter->second->second = value;
            list_.splice(list_.begin(), list_, iter->second);
        }
        else
        {
            // Add a new value to the cache
            list_.emplace_front(key, value);
            map_[key] = list_.begin();

            // If the cache is too large, remove the least recently used item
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
            MStatus     postEvaluation(const  MDGContext& context, const MEvaluationNode& evaluationNode, PostEvaluationType evalType) override;
            MStatus     compute(const MPlug &plug, MDataBlock &dataBlock);

    // static MStatus      onInitializePlugin();
    // static MStatus      onUninitializePlugin();

    static MStatus      getCacheKey(MObject &node, std::string &key);
    static MStatus      getCacheKeyFromMesh(MObject &meshObjA, MObject &meshObjB, std::string &key);

std::shared_ptr<SpatialDivisionKernel> getActiveKernel() const;
std::shared_ptr<SpatialDivisionKernel> createKernel(short kernelValue) const;
            MStatus     checkIntersections(MObject &meshAObject, MObject &meshBObject, std::shared_ptr<SpatialDivisionKernel> kernel, MMatrix offset);
            MStatus     preEvaluation(const MDGContext& context, const MEvaluationNode& evaluationNode) override;
            MStatus     getInputDagMesh(const MObject inputAttr, MFnMesh &outMesh) const;
            MStatus     getOffsetMatrix(const MObject inputAttr, MMatrix &outMatrix) const;
            MStatus     getChecksumA(int &outChecksum) const;
            MStatus     getChecksumB(int &outChecksum) const;
      MBoundingBox      getBoundingBox(const MObject &meshObject) const;
           MStatus      createMeshFromTriangles(const MObject& meshAObject, const MIntArray& intersectedTriangleIDs, MFnMesh& outputMeshFn);
            MStatus     getSmoothMode( const MObject inputAttr, int &outSmoothMode ) const;

             MPlug      meshAPlug() const { return MPlug(thisMObject(), meshA); }
             MPlug      meshBPlug() const { return MPlug(thisMObject(), meshB); }

public:
    static MObject      meshA;
    static MObject      meshB;
    static MObject      smoothMeshA;
    static MObject      smoothMeshB;
    static MObject      offsetMatrixA;
    static MObject      offsetMatrixB;
    static MObject      restIntersected;

    static MObject      vertexChecksumA;
    static MObject      vertexChecksumB;
    static MObject      showMeshA;
    static MObject      showMeshB;
    static MObject      kernelType;
    static MObject      collisionMode;

    static MObject      smoothModeA;
    static MObject      smoothModeB;
    static MObject      smoothLevelA;
    static MObject      smoothLevelB;

    static MObject      outputIntersected;
    
    static MString      NODE_NAME;
    static MTypeId      NODE_ID;

    static MString      drawDbClassification;
    static MString      drawRegistrantId;

  static CacheType      cache;
    std::unordered_set<int> intersectedFaceIdsA;
    std::unordered_set<int> intersectedFaceIdsB;

private:
    std::unique_ptr<EmbreeKernel> embreeA_;
    std::unique_ptr<EmbreeKernel> embreeB_;
    short               lastKernelType_ = -1;
    short               lastCollisionMode_ = -1;
    bool                hasComputed_ = false;
};
