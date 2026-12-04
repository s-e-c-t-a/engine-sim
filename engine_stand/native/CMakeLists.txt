# Based on Ange Yaghi's Engine Simulator. See physics/LICENSE and physics/README.md.
add_library(stand-physics STATIC
    # Source files
    "physics/src/audio_buffer.cpp"
    "physics/src/camshaft.cpp"
    "physics/src/crankshaft.cpp"
    "physics/src/combustion_chamber.cpp"
    "physics/src/connecting_rod.cpp"
    "physics/src/convolution_filter.cpp"
    "physics/src/cylinder_bank.cpp"
    "physics/src/cylinder_head.cpp"
    "physics/src/delay_filter.cpp"
    "physics/src/derivative_filter.cpp"
    "physics/src/direct_throttle_linkage.cpp"
    "physics/src/dynamometer.cpp"
    "physics/src/engine.cpp"
    "physics/src/exhaust_system.cpp"
    "physics/src/feedback_comb_filter.cpp"
    "physics/src/filter.cpp"
    "physics/src/fuel.cpp"
    "physics/src/function.cpp"
    "physics/src/gas_system.cpp"
    "physics/src/gaussian_filter.cpp"
    "physics/src/governor.cpp"
    "physics/src/ignition_module.cpp"
    "physics/src/impulse_response.cpp"
    "physics/src/intake.cpp"
    "physics/src/jitter_filter.cpp"
    "physics/src/leveling_filter.cpp"
    "physics/src/low_pass_filter.cpp"
    "physics/src/part.cpp"
    "physics/src/piston.cpp"
    "physics/src/piston_engine_simulator.cpp"
    "physics/src/simulator.cpp"
    "physics/src/standard_valvetrain.cpp"
    "physics/src/starter_motor.cpp"
    "physics/src/synthesizer.cpp"
    "physics/src/throttle.cpp"
    "physics/src/transmission.cpp"
    "physics/src/utilities.cpp"
    "physics/src/valvetrain.cpp"
    "physics/src/vehicle.cpp"
    "physics/src/vehicle_drag_constraint.cpp"
    "physics/src/vtec_valvetrain.cpp"

    # Include files
    "physics/include/audio_buffer.h"
    "physics/include/camshaft.h"
    "physics/include/crankshaft.h"
    "physics/include/combustion_chamber.h"
    "physics/include/connecting_rod.h"
    "physics/include/convolution_filter.h"
    "physics/include/cylinder_bank.h"
    "physics/include/cylinder_head.h"
    "physics/include/delay_filter.h"
    "physics/include/derivative_filter.h"
    "physics/include/direct_throttle_linkage.h"
    "physics/include/dynamometer.h"
    "physics/include/engine.h"
    "physics/include/exhaust_system.h"
    "physics/include/feedback_comb_filter.h"
    "physics/include/filter.h"
    "physics/include/fuel.h"
    "physics/include/function.h"
    "physics/include/gas_system.h"
    "physics/include/gaussian_filter.h"
    "physics/include/governor.h"
    "physics/include/ignition_module.h"
    "physics/include/impulse_response.h"
    "physics/include/intake.h"
    "physics/include/jitter_filter.h"
    "physics/include/leveling_filter.h"
    "physics/include/low_pass_filter.h"
    "physics/include/part.h"
    "physics/include/piston.h"
    "physics/include/piston_engine_simulator.h"
    "physics/include/simulator.h"
    "physics/include/standard_valvetrain.h"
    "physics/include/starter_motor.h"
    "physics/include/synthesizer.h"
    "physics/include/throttle.h"
    "physics/include/transmission.h"
    "physics/include/units.h"
    "physics/include/utilities.h"
    "physics/include/valvetrain.h"
    "physics/include/vehicle.h"
    "physics/include/vehicle_drag_constraint.h"
    "physics/include/vtec_valvetrain.h"
)

find_package(Threads REQUIRED)
target_link_libraries(stand-physics PUBLIC simple-2d-constraint-solver Threads::Threads)

target_include_directories(stand-physics
    PUBLIC physics/include "${PROJECT_SOURCE_DIR}/dependencies/submodules")

set_target_properties(stand-physics PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(engine-sim-stand SHARED stand.cpp stand.h)
target_link_libraries(engine-sim-stand PRIVATE stand-physics)
set_target_properties(engine-sim-stand PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN YES
    LIBRARY_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}"
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")

add_executable(engine-sim-test
    # Source files
    "physics/test/gas_system_tests.cpp"
    "physics/test/function_test.cpp"
    "physics/test/synthesizer_tests.cpp"
    "physics/test/external_combustion_tests.cpp"
)

target_link_libraries(engine-sim-test
    gtest_main
    stand-physics
    csv-io
)
set_target_properties(engine-sim-test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")

include(GoogleTest)
gtest_discover_tests(engine-sim-test WORKING_DIRECTORY "${PROJECT_BINARY_DIR}")
