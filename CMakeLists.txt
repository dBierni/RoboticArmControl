cmake_minimum_required(VERSION 3.10)

project(RoboticArmControl LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

add_library(robotic_arm_control
    src/TwoLinkArm.cpp
    src/PDController.cpp
    src/Linearizer.cpp
    src/LQR.cpp
    src/LQRController.cpp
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
