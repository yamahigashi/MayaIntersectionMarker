# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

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
