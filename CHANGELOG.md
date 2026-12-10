# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.3.0] - 2026-12-10

### Added
- **Self-intersection mode (`selfIntersection` / `si`)**: Single-mesh self-intersection detection via Embree `rtcCollide` with exact 1-ring shared-vertex and intra-polygon exclusion; works additively (union) when Mesh B / `extraMeshesB[]` are also connected. Selecting 1 mesh and running `intersectionMarker` enables `selfIntersection` automatically.
- **1-to-N multi-mesh intersection (`extraMeshesB[]`)**: Backward-compatible compound array plug allowing one primary Mesh A (e.g., character body) to be checked against any number of B meshes in a single node (`intersectionMarker` now accepts 1 or more selected meshes).
- **VP2 visualization controls**: Added `xrayMode` (`xr`), per-mesh `colorA` (`ca`) / `colorB` (`cb`, default pure red `(1, 0, 0)`), `opacity` (`op`, default `1.0`), and exact triangle-triangle intersection contour lines (`showContourLines`, `contourColor`, `contourLineWidth`), exposed in `AEintersectionMarkerTemplate.mel`.
- **Pipeline QA output plugs**: Added sorted, deduplicated `outIntersectedFacesA` (`ofa`) and `outIntersectedFacesB` (`ofb`) `MFnIntArrayData` output plugs (supporting `getAttr -time` non-normal `MDGContext` queries).
- **Embree Refit degradation guard**: Automatically triggers a full BVH rebuild when extreme non-rigid deformation expands/contracts the world AABB surface area beyond `4×` / `0.25×`.

### Changed
- **Performance (True BVH Refit + Fused Pass + Batched DrawOverride)**:
  - Enabled true `RTC_BUILD_QUALITY_REFIT` on topology-unchanged deformations with `MFnMesh::getVertices()` connectivity hashing (avoiding per-frame Maya triangulation), stationary-mesh commit skip, and world-AABB disjoint early-out.
  - Fused `getRawPoints()` 64-bit checksum and world-vertex transform into a single pass, and sharded contour line collection to eliminate mutex contention across TBB worker threads.
  - Eliminated unconditional `outSmoothMesh` pull when `smoothMode == 0` (~55× faster cold frame on 80k×2 meshes: ~1,200 ms → ~22 ms; warm deforming 80k×2: ~5.4–6.1 ms, 80k single-mesh self-intersection: ~6.1 ms).
  - Batched VP2 `DrawOverride` triangles into 1 draw call per mesh, reusing `EmbreeKernel` world-vertex cache directly, with `isAlwaysDirty = false`.

### Fixed
- **Geometry & Checksum (`src/utility.h`)**: Fixed `getVertexChecksum` sign-bit flip collision using `splitmix64` avalanche mixing (64-bit), and fixed cross-scale `intersectTriangleTriangle` false negative/positive by requiring parallel normals before entering the 2D coplanar branch.
- **Embree & Topology (`src/kernel/EmbreeKernel.*`)**: Shared a single ref-counted `RTCDevice` across scenes (fixing cross-device `rtcCollide` contract violation), removed worker-thread `MGlobal::displayError` calls, and detected connectivity/edge-flip topology changes (`polyFlipEdge`).
- **Node Thread Safety & DG Lifecycle (`src/intersectionMarkerNode.*`)**: Protected node state with `stateMutex_` and isolated non-normal `MDGContext` (Cached Playback / `getAttr -time`), moved `LRUCache` per-node with 64-bit topology-aware keys, restored `kUnknownParameter`, cleared stale hits on mesh disconnect, returned `kSuccess` on non-normal `postEvaluation`, and added `setDependentsDirty` + `extraMeshesB`/visual attribute dirty triggers.
- **DrawOverride (`src/intersectionMarkerDrawOverride.*`)**: Overrode `transform()` to identity (fixing double-transform when moving the marker transform) and replaced object-space normal offset with world-space triangle normals.
- **Command & Linux Menu (`src/intersectionMarkerCommand.*`, `scripts/userSetup.py`)**: Implemented full `redoIt()` / `undoIt()` with member modifiers and `setResult()`, and removed hardcoded `.mll` extension in `userSetup.py` for Linux compatibility.

## [1.2.0] - 2026-12-10

### Added
- Support for Maya 2026 and Maya 2027 (Windows and Linux) in module definition (`MayaIntersectionMarker.mod`), build scripts, and GitHub Actions release CI (Maya 2020–2027).
- `KDTreeKernel::intersectKernelKernel` implementation (previously an empty stub).

### Changed
- **Performance (Embree)**: Rewrote `EmbreeKernel` to keep a persistent `RTCDevice`, dynamic `RTCScene` (`RTC_SCENE_FLAG_DYNAMIC`), and `RTC_GEOMETRY_TYPE_USER` geometry with in-place BVH refit for topology-preserving deformations and `rtcCollide` SIMD/TBB traversal with lock-free per-face early-out.
- **Performance (Checksum & Extraction)**: Replaced `MItMeshVertex::getConnectedVertices` checksum loop with a contiguous `MFnMesh::getRawPoints()` hash and cached `MFnMesh::getTriangles()` topology extraction (~8–10× faster on 20k–80k triangle deforming meshes in Maya 2027).
- Linked `src/main.cpp` plugin version string (`kVERSION`) to `PROJECT_VERSION` from `CMakeLists.txt`.

### Fixed
- **Geometry (`src/utility.h`)**: Removed unconditional `return true;` in 2D coplanar triangle-triangle intersection, replaced with double-precision 2D SAT, and upgraded 3D narrow-phase intersection to local-origin double precision with scale-relative degeneracy checks.
- **Embree (`src/kernel/EmbreeKernel.*`)**: Fixed `LeafNode` losing primitives when `numPrims > 1` (`maxLeafSize = 8`), zero-initialized Embree handles, fixed `splitPrimitive` bounds copy UB, and added conservative outward rounding (`std::nextafter`) for float bounds.
- **Octree & KDTree (`src/kernel/OctreeKernel.cpp`, `src/kernel/KDTreeKernel.cpp`)**: Retained spanning triangles in internal nodes and traversed internal-node triangles in both K2T and K2K modes.
- **Node & Cache (`src/intersectionMarkerNode.*`)**: Included `kernelType` and `collisionMode` in the early-return guard and LRU cache key with non-symmetric hashing, added `std::mutex` synchronization to the LRU cache, fixed `collisionMode` read (`asBool()` → `asShort()`), and added missing `attributeAffects` dependencies (`smoothMesh*`, `smoothLevel*`, `smoothMode*`, `showMesh*`, `kernelType`, `collisionMode` → `vertexChecksum*` / `outputIntersected`).
- **Command (`src/intersectionMarkerCommand.cpp`)**: Connected `worldMatrix[instanceNumber]` instead of local `parent.matrix`, and unified `checkIntersections` point extraction to `MSpace::kObject`.
- **DrawOverride (`src/intersectionMarkerDrawOverride.*`)**: Fixed signed XOR checksum `<= 0` causing unnecessary per-frame redraw extraction and guarded empty vertex/edge draw calls.

## [1.1.0] - 2024-09-25

### Added
- Support for Maya 2025.
- Support for smooth / subdivision mesh preview inputs (`inSmoothMeshA/B`, `smoothModeA/B`, `smoothLevelA/B`).
- Menu registration for the `intersectionMarker` command.

### Fixed
- Fixed Attribute Editor scroll layout corruption in `AEintersectionMarkerTemplate.mel`.
- Reverted `DrawOverride` to ID-based face extraction for stability.

## [1.0.0] - 2023-12-11

### Added
- `KDTreeKernel::intersectKernelTriangle` implementation.
- Supplemental `colorscope` utility and updated build/deploy scripts.
- Automatic naming of created marker transform nodes and `setExistWithoutInConnections(false)` in `postConstructor`.

### Fixed
- Fixed missing `#include <memory>` for standard C++ headers.

## [0.1.0] - 2023-08-06

### Added
- Embree BVH kernel-to-kernel intersection support.
- `collisionMode` attribute (`Kernel to Triangle` / `Kernel to Kernel`) and `showMeshA` / `showMeshB` display toggles.

### Fixed
- Fixed false detection cases and removed leftover debug output.

## [0.0.1] - 2023-08-03

### Added
- Initial release of `MayaIntersectionMarker` with `MPxLocatorNode`, VP2 `MPxDrawOverride`, and Embree / Octree / KDTree spatial kernels.
