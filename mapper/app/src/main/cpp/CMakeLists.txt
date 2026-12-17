cmake_minimum_required(VERSION 3.22.1)
project(mapper CXX)

# The engine sources are Eigen-heavy (≈ 0.5–1 GB per compile); on a small machine a full-width ninja
# build can get OOM-killed. Compile at most 4 at once (Ninja job pool; ignored by other generators).
set_property(GLOBAL PROPERTY JOB_POOLS compile_pool=4)
set(CMAKE_JOB_POOL_COMPILE compile_pool)
add_library(detector SHARED detector.cpp)
target_compile_options(detector PRIVATE -O2 -Wall)
target_link_libraries(detector log)

# The batch 3D mapping (map3d/) is no longer built for the phone; its sources stay for the PC tools
# (mapping/native/build.sh) and the live engine reuses map3d/geom.cpp.

# The live mapper engine (live/live.hpp) + its JNI (live/jni_live.cpp). All live/*.cpp are compiled.
# The same sources are built for the PC by mapping/native/build.sh (live_sim, live_replay, tests).
# The engine reuses map3d/geom.cpp (five-point, pose refinement, triangulation).
file(GLOB LIVE_SRC CONFIGURE_DEPENDS live/*.cpp)
add_library(live SHARED ${LIVE_SRC} map3d/geom.cpp)
target_include_directories(live PRIVATE live map3d third_party/eigen)
target_compile_features(live PRIVATE cxx_std_17)
target_compile_options(live PRIVATE -O3 -ffp-contract=off -Wall -fexceptions -frtti -DNDEBUG -DEIGEN_NO_DEBUG)
target_link_libraries(live log)


# "Living paint" (Draw live): the firmware's own renderer (firmware/livemap/paint.h) for the preview.
add_library(paint SHARED paint/jni_paint.cpp)
target_include_directories(paint PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../firmware/livemap)
target_compile_features(paint PRIVATE cxx_std_17)
target_compile_options(paint PRIVATE -O2 -Wall)
