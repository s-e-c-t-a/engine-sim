cmake_minimum_required(VERSION 3.14)
project(engine-stand)

set(CMAKE_CXX_STANDARD 17)

# ========================================================
# GTEST

# The pinned GoogleTest predates the minimum policy level accepted by CMake 4.
if (CMAKE_VERSION VERSION_GREATER_EQUAL 4.0 AND NOT DEFINED CMAKE_POLICY_VERSION_MINIMUM)
    set(CMAKE_POLICY_VERSION_MINIMUM 3.10)
endif()
if (POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()
include(FetchContent)
FetchContent_Declare(
    googletest
    URL
    https://github.com/google/googletest/archive/609281088cfefc76f9d0ce82e1ff6c30cc3591e5.zip
)

set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

set_property(TARGET gmock PROPERTY FOLDER "gtest")
set_property(TARGET gmock_main PROPERTY FOLDER "gtest")
set_property(TARGET gtest PROPERTY FOLDER "gtest")
set_property(TARGET gtest_main PROPERTY FOLDER "gtest")

add_subdirectory(dependencies/submodules/simple-2d-constraint-solver EXCLUDE_FROM_ALL)
add_subdirectory(dependencies/submodules/csv-io EXCLUDE_FROM_ALL)
if (NOT MSVC)
    # Portability shims for the pinned solver, without patching the submodule.
    target_compile_definitions(simple-2d-constraint-solver PUBLIC __forceinline=inline)
    target_compile_options(simple-2d-constraint-solver PRIVATE -include cstring)
endif()
set_target_properties(simple-2d-constraint-solver PROPERTIES POSITION_INDEPENDENT_CODE ON)

enable_testing()
add_subdirectory(engine_stand/native)
