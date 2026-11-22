cmake_minimum_required(VERSION 3.15)
project(g3reg LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED CONFIG)
find_package(glog REQUIRED CONFIG)
find_package(OpenMP REQUIRED COMPONENTS CXX)
include(cmake/global_definition.cmake)

option(G3REG_WITH_3DMAC "Build the 3DMAC benchmark backend (requires igraph 0.9.9)" OFF)

add_library(g3reg_cloud STATIC src/cloud/pcd.cpp src/cloud/features.cpp src/cloud/filters.cpp)
set_target_properties(g3reg_cloud PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(g3reg_cloud PUBLIC
    "${PROJECT_SOURCE_DIR}/include" "${PROJECT_SOURCE_DIR}/Thirdparty/robot_utils/include")
target_link_libraries(g3reg_cloud PUBLIC Eigen3::Eigen PRIVATE OpenMP::OpenMP_CXX)

file(GLOB_RECURSE G3REG_SOURCES CONFIGURE_DEPENDS src/*.cpp src/*.cc)
list(FILTER G3REG_SOURCES EXCLUDE REGEX "/src/(cloud|back_end/mac3d)/")
add_library(g3reg STATIC ${G3REG_SOURCES})
add_library(G3REG::g3reg ALIAS g3reg)
target_include_directories(g3reg PUBLIC "${PROJECT_SOURCE_DIR}/include" "${PROJECT_BINARY_DIR}/include")

if(G3REG_WITH_3DMAC)
    find_package(igraph 0.9.9 EXACT REQUIRED CONFIG)
    target_sources(g3reg PRIVATE src/back_end/mac3d/mac_reg.cpp)
    target_compile_definitions(g3reg PRIVATE G3REG_WITH_3DMAC)
    target_link_libraries(g3reg PRIVATE igraph::igraph)
endif()

add_subdirectory(Thirdparty/clique_solver)
add_subdirectory(Thirdparty/robot_utils)
add_subdirectory(Thirdparty/fpfh_matcher)
add_subdirectory(Thirdparty/backward-cpp)

if(TARGET yaml-cpp::yaml-cpp)
    set(G3REG_YAML_TARGET yaml-cpp::yaml-cpp)
else()
    set(G3REG_YAML_TARGET yaml-cpp)
endif()
target_link_libraries(g3reg PUBLIC Eigen3::Eigen ${G3REG_YAML_TARGET} glog::glog OpenMP::OpenMP_CXX
    g3reg_cloud CLIQUE_SOLVER::mac_solver ROBOT_UTILS::robot_utils FPFH_MATCHER::fpfh_matcher)

if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/bin")
endif()
foreach(example IN ITEMS reg_bm matching_bm demo_reg demo_seg)
    add_executable(${example} examples/${example}.cpp ${BACKWARD_ENABLE})
    add_backward(${example})
    target_link_libraries(${example} PRIVATE G3REG::g3reg)
endforeach()
