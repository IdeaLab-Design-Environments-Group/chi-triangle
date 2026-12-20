cmake_minimum_required(VERSION 3.20)
project(chitriangle LANGUAGES CXX)

# Directional v3 headers use C++20.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

include(FetchContent)

# Header-only deps: SOURCE_SUBDIR points at a missing folder so their own CMake never runs.
FetchContent_Declare(
  directional
  GIT_REPOSITORY https://github.com/avaxman/Directional.git
  GIT_TAG v3.0.0
  GIT_SHALLOW TRUE
  GIT_SUBMODULES ""
  SOURCE_SUBDIR no-cmake
)
FetchContent_Declare(
  libigl
  GIT_REPOSITORY https://github.com/libigl/libigl.git
  GIT_TAG v2.6.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR no-cmake
)
FetchContent_Declare(
  json
  URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_Declare(
  cdt
  GIT_REPOSITORY https://github.com/artem-ogre/CDT.git
  GIT_TAG 2.1.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR no-cmake
)
set(CLIPPER2_UTILS OFF CACHE BOOL "" FORCE)
set(CLIPPER2_EXAMPLES OFF CACHE BOOL "" FORCE)
set(CLIPPER2_TESTS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
  clipper2
  GIT_REPOSITORY https://github.com/AngusJohnson/Clipper2.git
  GIT_TAG Clipper2_2.0.1
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR CPP
)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(FAST_BUILD ON CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
  highs
  GIT_REPOSITORY https://github.com/ERGO-Code/HiGHS.git
  GIT_TAG v1.16.1
  GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(directional libigl json cdt clipper2 highs)

add_library(geometry_deps INTERFACE)
# Eigen comes vendored inside Directional, the version it is tested against.
target_include_directories(geometry_deps SYSTEM INTERFACE
  ${directional_SOURCE_DIR}/external/eigen
  ${directional_SOURCE_DIR}/include
  ${libigl_SOURCE_DIR}/include)

add_library(chitri
  src/params.cpp
  src/net.cpp
  src/graph.cpp
  src/router.cpp
  src/verify.cpp
  src/threading.cpp
  src/freespace.cpp
  src/homotopy.cpp
  src/funnel.cpp
  src/milp.cpp
  src/overlap.cpp
  src/cables.cpp
  src/select.cpp
)
target_include_directories(chitri PUBLIC include)
target_link_libraries(chitri PUBLIC geometry_deps nlohmann_json::nlohmann_json)
target_include_directories(chitri SYSTEM PRIVATE ${cdt_SOURCE_DIR}/CDT/include)
target_link_libraries(chitri PRIVATE Clipper2 highs::highs)
# HiGHS headers warn under -Wextra; treat them as system headers
get_target_property(highs_includes highs::highs INTERFACE_INCLUDE_DIRECTORIES)
target_include_directories(chitri SYSTEM PRIVATE ${highs_includes})

# KiCad footprint reader from chitos; part sizes come from the fab library copied into footprints/
add_library(kicad STATIC third_party/kicad/kicad.cpp)
target_include_directories(kicad PUBLIC third_party/kicad)
target_link_libraries(chitri PRIVATE kicad)
target_compile_definitions(chitri PRIVATE CHITRI_FOOTPRINT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../footprints/fab")
target_compile_options(chitri PRIVATE -Wall -Wextra -Wpedantic)

add_executable(route src/route_main.cpp)
target_link_libraries(route PRIVATE chitri)

option(CHITRI_BUILD_TESTS "Build the tests" ON)
if(CHITRI_BUILD_TESTS)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.17.0.zip
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  FetchContent_MakeAvailable(googletest)

  add_executable(chitri_tests
    tests/net_test.cpp
    tests/graph_test.cpp
    tests/router_test.cpp
    tests/verify_test.cpp
    tests/params_test.cpp
    tests/footprint_test.cpp
    tests/space_test.cpp
    tests/threading_test.cpp
    tests/overlap_test.cpp
    tests/cables_test.cpp
    tests/freespace_test.cpp
    tests/homotopy_test.cpp
    tests/funnel_test.cpp
    tests/milp_test.cpp
  )
  target_link_libraries(chitri_tests PRIVATE chitri GTest::gtest_main)

  # one process: tests share the board and the solve they build
  enable_testing()
  add_test(NAME chitri_tests COMMAND chitri_tests)
endif()

# pogo, field, lanes and graph construction
target_sources(chitri PRIVATE src/pogo.cpp src/field.cpp src/lanes.cpp src/directional_ops.cpp src/board.cpp src/solve.cpp src/export.cpp src/footprint.cpp src/space.cpp)
if(CHITRI_BUILD_TESTS)
  target_sources(chitri_tests PRIVATE tests/pogo_test.cpp tests/field_test.cpp tests/lanes_test.cpp tests/board_test.cpp tests/solve_test.cpp tests/export_test.cpp)
endif()
