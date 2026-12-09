cmake_minimum_required(VERSION 3.5)
project(MayaIntersectionMarker VERSION 1.2.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-DPROJECT_VERSION="${PROJECT_VERSION}")

set(CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
set(CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
SET(MAYA_VERSION 2023 CACHE STRING "Maya version number")
SET(MODULE_NAME ${PROJECT_NAME} CACHE STRING "Name of the module")

file(GLOB_RECURSE SOURCE_FILES "src/*.*")

FIND_PACKAGE(Maya REQUIRED)
FIND_PACKAGE(OpenMP REQUIRED)
FIND_PACKAGE(embree 4.0 REQUIRED)

message(STATUS "MAYA_INCLUDE_DIR: ${MAYA_INCLUDE_DIR}")
message(STATUS "OPENGL_INCLUDE_DIRS: ${OPENGL_INCLUDE_DIRS}")
message(STATUS "GLUT_INCLUDE_DIRS: ${GLUT_INCLUDE_DIRS}")
message(STATUS "GLM_DIR: ${GLM_DIR}")

set_property(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY VS_STARTUP_PROJECT ${PROJECT_NAME})

include_directories(${MAYA_INCLUDE_DIR} maya lib ${OPENGL_INCLUDE_DIRS} ${GLUT_INCLUDE_DIRS} ${GLM_DIR})
link_directories(${MAYA_LIBRARY_DIR})
add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES})
target_link_libraries(${PROJECT_NAME} PRIVATE ${MAYA_LIBRARIES} ${OPENGL_LIBRARIES})
if(OpenMP_CXX_FOUND)
    target_link_libraries(${PROJECT_NAME} PRIVATE OpenMP::OpenMP_CXX)
endif()
target_link_libraries(${PROJECT_NAME} PRIVATE embree)

get_property(dirs TARGET ${PROJECT_NAME} PROPERTY INCLUDE_DIRECTORIES)
foreach(dir ${dirs})
  message(STATUS "dir='${dir}'")
endforeach()

MAYA_PLUGIN(${PROJECT_NAME})

if(WIN32)
    set(MAYA_PLATFORM "win64")
elseif(APPLE)
    set(MAYA_PLATFORM "mac")
else()
    set(MAYA_PLATFORM "linux")
    set_target_properties(${PROJECT_NAME} PROPERTIES
        BUILD_RPATH "$ORIGIN/../../../shared/linux"
        INSTALL_RPATH "$ORIGIN/../../../shared/linux"
    )
endif()

install(TARGETS ${PROJECT_NAME} ${MAYA_TARGET_TYPE} DESTINATION ${MODULE_NAME}/plug-ins/${MAYA_PLATFORM}/${MAYA_VERSION})
