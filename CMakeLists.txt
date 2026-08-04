cmake_minimum_required(VERSION 3.14)

project(RoboticArmControl LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 REQUIRED)

add_library(robotic_arm_control
        src/TwoLinkArm.cpp
        src/PDController.cpp
        src/Linearizer.cpp
        src/LQR.cpp
        src/LQRController.cpp
        src/MPC.cpp
        src/MPCController.cpp
        src/RK4.cpp
)

target_include_directories(robotic_arm_control
        PUBLIC
        ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(robotic_arm_control
        PUBLIC
        Eigen3::Eigen
)

add_executable(two_link_arm
        src/main.cpp
)

target_link_libraries(two_link_arm
        PRIVATE
        robotic_arm_control
)

include(CTest)

if (BUILD_TESTING)
    include(FetchContent)

    FetchContent_Declare(
            googletest
            URL https://github.com/google/googletest/archive/refs/tags/v1.17.0.zip
    )

    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)

    FetchContent_MakeAvailable(googletest)

    add_executable(robotic_arm_tests
            tests/test_two_link_arm.cpp
            tests/test_rk4.cpp
    )

    target_link_libraries(robotic_arm_tests
            PRIVATE
            robotic_arm_control
            GTest::gtest_main
    )

    include(GoogleTest)

    gtest_discover_tests(robotic_arm_tests)
endif ()