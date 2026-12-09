cmake_minimum_required(VERSION 3.15)
project(MayaIntersectionMarkerTests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()

find_package(Threads REQUIRED)

# Resolve GLM include directory:
# 1. Explicit -DGLM_DIR=...
# 2. Local ../lib/glm
# 3. System find_package(glm QUIET)
set(GLM_DIR "" CACHE PATH "Path to GLM root directory containing glm/glm.hpp")
set(GLM_INCLUDE_PATH "")

if(GLM_DIR AND EXISTS "${GLM_DIR}/glm/glm.hpp")
    set(GLM_INCLUDE_PATH "${GLM_DIR}")
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../lib/glm/glm/glm.hpp")
    set(GLM_INCLUDE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../lib/glm")
else()
    find_package(glm QUIET)
    if(NOT glm_FOUND)
        message(FATAL_ERROR "GLM not found. Pass -DGLM_DIR=/path/to/glm or install glm.")
    endif()
endif()

# ---------------------------------------------------------------------------
# test_p0: Geometry narrow-phase + Octree/KDTree/Embree kernels vs oracle
# ---------------------------------------------------------------------------
add_executable(test_p0
    test_p0.cpp
    embree_mock.cpp
    ../src/kernel/OctreeKernel.cpp
    ../src/kernel/KDTreeKernel.cpp
    ../src/kernel/EmbreeKernel.cpp
)

target_include_directories(test_p0 PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/maya_stubs
    ${CMAKE_CURRENT_SOURCE_DIR}/embree_stubs
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

if(GLM_INCLUDE_PATH)
    target_include_directories(test_p0 PRIVATE ${GLM_INCLUDE_PATH})
else()
    target_link_libraries(test_p0 PRIVATE glm::glm)
endif()

if(MSVC)
    target_compile_definitions(test_p0 PRIVATE NOMINMAX)
    target_compile_options(test_p0 PRIVATE /W3)
else()
    target_compile_options(test_p0 PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-unused-variable -Wno-unused-function)
endif()

add_test(NAME p0_geometry_and_kernels COMMAND test_p0)

# ---------------------------------------------------------------------------
# test_cache: LRU cache key hashing, differentiation, and thread safety
# ---------------------------------------------------------------------------
add_executable(test_cache
    test_cache.cpp
)

target_link_libraries(test_cache PRIVATE Threads::Threads)

if(MSVC)
    target_compile_definitions(test_cache PRIVATE NOMINMAX)
    target_compile_options(test_cache PRIVATE /W3)
else()
    target_compile_options(test_cache PRIVATE -Wall -Wextra)
endif()

add_test(NAME cache_and_concurrency COMMAND test_cache)
