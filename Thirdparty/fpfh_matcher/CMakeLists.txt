cmake_minimum_required(VERSION 3.5)
project(fpfh_matcher)

include(GNUInstallDirs)

FILE(GLOB_RECURSE ALL_SRC "src/*.c*" "include/*.h*")
add_library(${PROJECT_NAME} SHARED ${ALL_SRC})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_link_libraries(${PROJECT_NAME} PUBLIC g3reg_cloud)

find_package(Eigen3 REQUIRED)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)

add_library(FPFH_MATCHER::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
