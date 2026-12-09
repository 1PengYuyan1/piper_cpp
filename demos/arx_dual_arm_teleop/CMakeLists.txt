cmake_minimum_required(VERSION 3.10)
project(arx_dual_arm_teleop VERSION 2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

if(NOT TARGET piper_cpp)
    set(PIPER_CPP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../piper_cpp")
    if(EXISTS "${PIPER_CPP_DIR}/CMakeLists.txt")
        set(BUILD_TESTING OFF CACHE BOOL "Disable piper_cpp unit tests" FORCE)
        add_subdirectory("${PIPER_CPP_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/piper_cpp_build" EXCLUDE_FROM_ALL)
    else()
        find_package(piper_cpp REQUIRED)
    endif()
endif()

add_executable(arx_to_piper_teleop
    src/main.cpp
    src/Config/teleop_config.cpp
    src/Comm/udp_receiver.cpp
    src/Kinematics/piper_ik.cpp
    src/Control/arm_channel.cpp
    src/Control/dual_arm_teleop.cpp
)

target_include_directories(arx_to_piper_teleop PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(arx_to_piper_teleop PRIVATE
    piper_cpp
    Eigen3::Eigen
)

find_package(GTest)
if(GTest_FOUND)
    enable_testing()
    add_executable(piper_ik_test
        test/piper_ik_test.cpp
        src/Kinematics/piper_ik.cpp
    )
    target_include_directories(piper_ik_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(piper_ik_test PRIVATE
        piper_cpp
        Eigen3::Eigen
        GTest::Main
    )
    add_test(NAME piper_ik_test COMMAND piper_ik_test)
endif()
