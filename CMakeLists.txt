cmake_minimum_required(VERSION 3.16)
project(hsio VERSION 0.1.0 LANGUAGES CXX)
include(CTest)
option(HSIO_EVALUATION "Build standalone TIO runner and evo scorer" ON)

find_package(Eigen3 3.4 CONFIG REQUIRED)
add_library(hsio src/odometry.cpp src/impulse.cpp src/turn.cpp src/bias.cpp)
target_include_directories(hsio PUBLIC include)
target_link_libraries(hsio PUBLIC Eigen3::Eigen)
target_compile_features(hsio PUBLIC cxx_std_17)
target_compile_options(hsio PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_TESTING)
    add_executable(hsio_test tests/odometry_test.cpp)
    target_link_libraries(hsio_test PRIVATE hsio)
    add_test(NAME odometry COMMAND hsio_test)
endif()

if(HSIO_EVALUATION)
    find_package(Threads REQUIRED)
    if(DEFINED ENV{PIXI_PROJECT_ROOT})
        set(OPENSSL_ROOT_DIR "$ENV{CONDA_PREFIX}")
        # Discard host pkg-config hints from pre-Pixi CMake build trees.
        if(
            OPENSSL_CRYPTO_LIBRARY
            AND NOT OPENSSL_CRYPTO_LIBRARY MATCHES "^${OPENSSL_ROOT_DIR}/"
        )
            unset(OPENSSL_CRYPTO_LIBRARY CACHE)
            unset(OPENSSL_INCLUDE_DIR CACHE)
            unset(OPENSSL_SSL_LIBRARY CACHE)
        endif()
    endif()
    find_package(OpenSSL 3 REQUIRED COMPONENTS Crypto)
    if(
        DEFINED ENV{PIXI_PROJECT_ROOT}
        AND NOT OPENSSL_CRYPTO_LIBRARY MATCHES "^${OPENSSL_ROOT_DIR}/"
    )
        message(FATAL_ERROR "OpenSSL must come from the active Pixi prefix")
    endif()
    find_package(Python 3.11 REQUIRED COMPONENTS Interpreter Development)
    find_package(pybind11 CONFIG REQUIRED)
    add_library(hsio_io tools/io.cpp)
    target_link_libraries(hsio_io PUBLIC hsio PRIVATE OpenSSL::Crypto)
    target_include_directories(hsio_io PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
    add_executable(hsio_replay tools/replay.cpp)
    target_link_libraries(hsio_replay PRIVATE hsio_io Threads::Threads)
    add_executable(hsio_score tools/score.cpp tools/evo.cpp)
    target_link_libraries(hsio_score PRIVATE hsio_io pybind11::embed)
    add_executable(hsio_compare tools/compare.cpp)
    target_link_libraries(hsio_compare PRIVATE hsio_io)
    if(BUILD_TESTING)
        add_executable(hsio_io_test tests/io_test.cpp)
        target_link_libraries(hsio_io_test PRIVATE hsio_io)
        add_test(NAME tio_io COMMAND hsio_io_test)
        add_test(
            NAME replay_default
            COMMAND
                "${CMAKE_COMMAND}" -DREPLAY=$<TARGET_FILE:hsio_replay> -P
                "${CMAKE_CURRENT_SOURCE_DIR}/tests/replay_default.cmake"
        )
        add_executable(hsio_reference_test tests/reference_test.cpp)
        target_link_libraries(hsio_reference_test PRIVATE hsio_io)
        add_test(NAME reference_integrity COMMAND hsio_reference_test)
        file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/evo-home")
        add_test(NAME evo_numeric COMMAND hsio_score --self-test yes)
        add_test(NAME evo_rpe_cli COMMAND evo_rpe tum --help)
        add_test(NAME evo_ape_cli COMMAND evo_ape tum --help)
        set_tests_properties(
            evo_numeric
            evo_ape_cli
            evo_rpe_cli
            PROPERTIES
                RUN_SERIAL TRUE
                ENVIRONMENT
                    "HOME=${CMAKE_CURRENT_BINARY_DIR}/evo-home;MPLBACKEND=Agg"
        )
    endif()
    foreach(target hsio_io hsio_replay hsio_score hsio_compare)
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endforeach()
endif()
