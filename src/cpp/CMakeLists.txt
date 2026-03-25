cmake_minimum_required(VERSION 3.15)
project(puzzle-geometry VERSION 0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ── Library ──────────────────────────────────────────────────────────────────

add_library(puzzle-geometry
    puzzle-geometry/Quat.cpp
    puzzle-geometry/Perm.cpp
    puzzle-geometry/SchreierSims.cpp
    puzzle-geometry/FaceNameSwizzler.cpp
    puzzle-geometry/PlatonicGenerator.cpp
    puzzle-geometry/pgPuzzles.cpp
    puzzle-geometry/FaceRenamingMapper.cpp
    puzzle-geometry/NxNxNCubeMapper.cpp
    puzzle-geometry/SkewbNotationMapper.cpp
    puzzle-geometry/PyraminxNotationMapper.cpp
    puzzle-geometry/FTONotationMapper.cpp
    puzzle-geometry/MegaminxScramblingNotationMapper.cpp
    puzzle-geometry/PermOriSet.cpp
    puzzle-geometry/NotationMapper.cpp
    puzzle-geometry/PuzzleGeometry.cpp
)

target_include_directories(puzzle-geometry PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# ── CLI binary ────────────────────────────────────────────────────────────────

add_executable(puzzle-geometry-bin puzzle-geometry-bin.cpp)
target_link_libraries(puzzle-geometry-bin PRIVATE puzzle-geometry)

# ── Compiler warnings ─────────────────────────────────────────────────────────

if(MSVC)
    target_compile_options(puzzle-geometry PRIVATE /W4)
    target_compile_options(puzzle-geometry-bin PRIVATE /W4)
else()
    target_compile_options(puzzle-geometry PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(puzzle-geometry-bin PRIVATE -Wall -Wextra -Wpedantic)
endif()
