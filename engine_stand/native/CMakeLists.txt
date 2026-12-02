add_library(engine-sim-stand SHARED stand.cpp stand.h)
target_include_directories(engine-sim-stand PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(engine-sim-stand PRIVATE engine-sim)
set_target_properties(engine-sim-stand PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN YES
    LIBRARY_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}"
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
